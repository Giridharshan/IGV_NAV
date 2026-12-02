#include "rocker_bogie_hardware/esp32_drive_imu_hardware.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace rocker_bogie_hardware
{

namespace
{

constexpr std::array<const char *, 10> kImuInterfaceSuffixes = {
  "orientation.x",
  "orientation.y",
  "orientation.z",
  "orientation.w",
  "angular_velocity.x",
  "angular_velocity.y",
  "angular_velocity.z",
  "linear_acceleration.x",
  "linear_acceleration.y",
  "linear_acceleration.z",
};

const char * imu_type_to_str(uint8_t imu_type)
{
  switch (imu_type) {
    case IMU_MPU6050:
      return "MPU6050";
    case IMU_BNO055:
      return "BNO055";
    case IMU_ICM20948:
      return "ICM20948";
    case IMU_NONE:
      return "NONE";
    default:
      return "UNKNOWN";
  }
}

bool has_interface(
  const std::vector<hardware_interface::InterfaceInfo> & list, const std::string & name)
{
  for (const auto & iface : list) {
    if (iface.name == name) {
      return true;
    }
  }
  return false;
}

}  // namespace

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  auto cfg_it = info_.hardware_parameters.find("config_file");
  if (cfg_it == info_.hardware_parameters.end() || cfg_it->second.empty()) {
    RCLCPP_ERROR(get_logger(), "Missing required <param name=\"config_file\"> in <ros2_control>");
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::string err;
  if (!load_hardware_config_from_yaml(cfg_it->second, config_, err)) {
    RCLCPP_ERROR(get_logger(), "Failed to load ESP32 hardware config: %s", err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  expected_config_crc32_ = compute_config_crc32(config_.esp_cfg);

  // Validate all 6 wheel joints exist with velocity cmd + position/velocity state.
  const auto & expected_joints = expected_wheel_joint_names();
  for (const auto & expected_name : expected_joints) {
    bool found = false;
    for (const auto & joint : info_.joints) {
      if (joint.name != expected_name) {
        continue;
      }
      found = true;
      if (!has_interface(joint.command_interfaces, hardware_interface::HW_IF_VELOCITY) ||
        !has_interface(joint.state_interfaces, hardware_interface::HW_IF_POSITION) ||
        !has_interface(joint.state_interfaces, hardware_interface::HW_IF_VELOCITY))
      {
        RCLCPP_ERROR(
          get_logger(),
          "Joint '%s' must define command_interface 'velocity' and state_interfaces 'position' & 'velocity'",
          expected_name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      break;
    }
    if (!found) {
      RCLCPP_ERROR(
        get_logger(), "Missing wheel joint '%s' in <ros2_control>", expected_name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // Validate IMU sensor interfaces if configured.
  if (config_.esp_cfg.imu_type != IMU_NONE) {
    if (info_.sensors.empty()) {
      RCLCPP_ERROR(
        get_logger(),
        "IMU enabled in config but no <sensor> defined inside <ros2_control>");
      return hardware_interface::CallbackReturn::ERROR;
    }
    imu_sensor_name_ = info_.sensors.front().name;
    for (const char * suffix : kImuInterfaceSuffixes) {
      if (!has_interface(info_.sensors.front().state_interfaces, suffix)) {
        RCLCPP_ERROR(
          get_logger(),
          "Sensor '%s' is missing required state_interface '%s'",
          imu_sensor_name_.c_str(), suffix);
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "Initialized Esp32DriveImuHardware (port=%s, ticks_per_rev=%.2f, config_crc32=0x%08x)",
    config_.serial_port.c_str(),
    static_cast<double>(config_.esp_cfg.ticks_per_rev),
    expected_config_crc32_);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  handles_cached_ = false;
  seen_first_telemetry_ = false;
  consecutive_comm_errors_ = 0;
  motors_enabled_ = false;
  reconfig_cooldown_cycles_ = 0;

  std::string err;
  if (!serial_.open(config_.serial_port, config_.baud_rate, err)) {
    RCLCPP_ERROR(get_logger(), "%s", err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Brief wait in case USB-CDC just enumerated, then push configuration handshake.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  serial_.flush();

  if (!send_config_and_wait_ack()) {
    serial_.close();
    return hardware_interface::CallbackReturn::ERROR;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  motors_enabled_ = false;
  if (serial_.is_open()) {
    (void)send_command(false);
    serial_.close();
  }
  handles_cached_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  (void)try_cache_interface_handles();
  if (handles_cached_) {
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      (void)set_command(wheel_vel_cmds_[i], 0.0, false);
    }
  }
  motors_enabled_ = true;
  if (!send_command(true)) {
    RCLCPP_ERROR(get_logger(), "Failed to send activation command to ESP32-S3");
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "ESP32-S3 drive hardware activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  motors_enabled_ = false;
  if (handles_cached_) {
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      (void)set_command(wheel_vel_cmds_[i], 0.0, false);
    }
  }
  if (serial_.is_open()) {
    (void)send_command(false);
  }
  RCLCPP_INFO(get_logger(), "ESP32-S3 drive hardware deactivated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_shutdown(
  const rclcpp_lifecycle::State & prev)
{
  return on_cleanup(prev);
}

hardware_interface::CallbackReturn Esp32DriveImuHardware::on_error(
  const rclcpp_lifecycle::State & prev)
{
  (void)on_cleanup(prev);
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool Esp32DriveImuHardware::send_config_and_wait_ack()
{
  uint8_t frame[MAX_COBS_FRAME_SIZE]{};
  std::vector<uint8_t> ack_payload;
  const int per_try_ms = std::max(250, config_.handshake_timeout_ms / 4);

  for (int attempt = 1; attempt <= 4; ++attempt) {
    config_.esp_cfg.msg_id = MSG_CONFIG;
    config_.esp_cfg.protocol_version = PROTOCOL_VERSION;
    config_.esp_cfg.seq = ++cfg_seq_;

    std::size_t frame_len = 0;
    if (!encode_packet_frame(config_.esp_cfg, frame, sizeof(frame), frame_len)) {
      RCLCPP_ERROR(get_logger(), "Failed to encode PiToEspConfig packet");
      return false;
    }
    if (!serial_.write_bytes(frame, frame_len, 25)) {
      RCLCPP_WARN(get_logger(), "Config write failed on attempt %d/4", attempt);
      continue;
    }

    if (serial_.wait_for_frame(MSG_CONFIG_ACK, per_try_ms, ack_payload) &&
      ack_payload.size() == sizeof(EspToPiConfigAck))
    {
      EspToPiConfigAck ack{};
      std::memcpy(&ack, ack_payload.data(), sizeof(ack));
      if (ack.seq_ack != cfg_seq_) {
        continue;
      }
      if (ack.status != ACK_OK) {
        RCLCPP_ERROR(
          get_logger(),
          "ESP32-S3 rejected config (status=0x%02x, imu=%s @ 0x%02x)%s",
          ack.status,
          imu_type_to_str(ack.detected_imu_type),
          ack.detected_imu_addr,
          ((ack.status & ACK_ERR_IMU_INIT) != 0)
            ? " — set imu_type: \"none\" in esp32_hardware_params.yaml if testing without an IMU"
            : "");
        return false;
      }
      if (ack.config_crc32 != expected_config_crc32_) {
        RCLCPP_ERROR(
          get_logger(),
          "ESP32-S3 config CRC32 mismatch (expected=0x%08x, ack=0x%08x)",
          expected_config_crc32_, ack.config_crc32);
        return false;
      }
      RCLCPP_INFO(
        get_logger(),
        "ESP32-S3 configured (CRC32=0x%08x, IMU=%s @ 0x%02x)",
        ack.config_crc32,
        imu_type_to_str(ack.detected_imu_type),
        ack.detected_imu_addr);
      return true;
    }
    RCLCPP_WARN(get_logger(), "Timed out waiting for EspToPiConfigAck (attempt %d/4)", attempt);
  }

  RCLCPP_ERROR(get_logger(), "ESP32-S3 did not acknowledge configuration handshake");
  return false;
}

bool Esp32DriveImuHardware::send_command(bool enable_motors)
{
  PiToEspCommand cmd{};
  cmd.msg_id = MSG_COMMAND;
  cmd.flags = enable_motors ? CMD_FLAG_ENABLE_MOTORS : 0;
  cmd.seq = ++cmd_seq_;

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    double vel = 0.0;
    if (enable_motors && handles_cached_) {
      double raw_cmd = 0.0;
      if (get_command(wheel_vel_cmds_[i], raw_cmd, false) && std::isfinite(raw_cmd)) {
        vel = raw_cmd;
      }
    }
    cmd.target_vel_rad_s[i] = static_cast<float>(vel);
  }

  uint8_t frame[MAX_COBS_FRAME_SIZE]{};
  std::size_t frame_len = 0;
  if (!encode_packet_frame(cmd, frame, sizeof(frame), frame_len)) {
    return false;
  }
  return serial_.write_bytes(frame, frame_len, 5);
}

bool Esp32DriveImuHardware::try_cache_interface_handles()
{
  if (handles_cached_) {
    return true;
  }

  const auto & wheel_names = expected_wheel_joint_names();
  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    const std::string cmd_name = wheel_names[i] + "/" + hardware_interface::HW_IF_VELOCITY;
    const std::string pos_name = wheel_names[i] + "/" + hardware_interface::HW_IF_POSITION;
    const std::string vel_name = wheel_names[i] + "/" + hardware_interface::HW_IF_VELOCITY;
    if (!has_command(cmd_name) || !has_state(pos_name) || !has_state(vel_name)) {
      return false;
    }
    wheel_vel_cmds_[i] = get_command_interface_handle(cmd_name);
    wheel_pos_states_[i] = get_state_interface_handle(pos_name);
    wheel_vel_states_[i] = get_state_interface_handle(vel_name);
  }

  if (config_.esp_cfg.imu_type != IMU_NONE) {
    for (std::size_t i = 0; i < kImuInterfaceSuffixes.size(); ++i) {
      const std::string iface = imu_sensor_name_ + "/" + kImuInterfaceSuffixes[i];
      if (!has_state(iface)) {
        return false;
      }
      imu_states_[i] = get_state_interface_handle(iface);
    }
  }

  handles_cached_ = true;

  // Initialize states cleanly before first telemetry arrives.
  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    (void)set_state(wheel_pos_states_[i], 0.0, false);
    (void)set_state(wheel_vel_states_[i], 0.0, false);
  }
  if (config_.esp_cfg.imu_type != IMU_NONE) {
    for (std::size_t i = 0; i < 10; ++i) {
      (void)set_state(imu_states_[i], (i == 3) ? 1.0 : 0.0, false);
    }
  }
  return true;
}

void Esp32DriveImuHardware::apply_telemetry(const EspToPiTelemetry & telem)
{
  if (!try_cache_interface_handles()) {
    return;
  }

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    const double pos_rad =
      ticks_to_radians(telem.encoder_ticks[i], static_cast<double>(config_.esp_cfg.ticks_per_rev));
    const double vel_rad_s = std::isfinite(telem.wheel_vel_rad_s[i])
      ? static_cast<double>(telem.wheel_vel_rad_s[i])
      : 0.0;
    (void)set_state(wheel_pos_states_[i], pos_rad, false);
    (void)set_state(wheel_vel_states_[i], vel_rad_s, false);
  }

  if (config_.esp_cfg.imu_type != IMU_NONE) {
    double q_out[4]{0.0, 0.0, 0.0, 1.0};
    double gyro_out[3]{0.0, 0.0, 0.0};
    double accel_out[3]{0.0, 0.0, 0.0};
    apply_imu_mount_rotation(
      config_.imu_mount_rpy,
      telem.imu_quat,
      telem.imu_gyro,
      telem.imu_accel,
      q_out,
      gyro_out,
      accel_out);

    for (std::size_t i = 0; i < 4; ++i) {
      (void)set_state(imu_states_[i], q_out[i], false);
    }
    for (std::size_t i = 0; i < 3; ++i) {
      (void)set_state(imu_states_[4 + i], gyro_out[i], false);
      (void)set_state(imu_states_[7 + i], accel_out[i], false);
    }
  }
}

hardware_interface::return_type Esp32DriveImuHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!serial_.is_open()) {
    return hardware_interface::return_type::ERROR;
  }

  bool got_telem = false;
  EspToPiTelemetry latest{};
  serial_.drain_frames([&](const uint8_t * payload, std::size_t len) {
    if (len == sizeof(EspToPiTelemetry) && payload[0] == MSG_TELEMETRY) {
      std::memcpy(&latest, payload, sizeof(latest));
      got_telem = true;
    }
  });

  if (!got_telem) {
    if (seen_first_telemetry_) {
      ++consecutive_comm_errors_;
      if (consecutive_comm_errors_ > config_.max_comm_errors) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Lost telemetry from ESP32-S3 for %d cycles", consecutive_comm_errors_);
        return hardware_interface::return_type::ERROR;
      }
    }
    return hardware_interface::return_type::OK;
  }

  seen_first_telemetry_ = true;
  consecutive_comm_errors_ = 0;

  if ((latest.status_flags & TELEM_FLAG_CONFIGURED) == 0 ||
    latest.active_config_crc32 != expected_config_crc32_)
  {
    if (reconfig_cooldown_cycles_ <= 0) {
      RCLCPP_WARN(
        get_logger(),
        "ESP32-S3 unconfigured or CRC mismatch (0x%08x vs 0x%08x) — re-sending init config",
        latest.active_config_crc32, expected_config_crc32_);
      uint8_t frame[MAX_COBS_FRAME_SIZE]{};
      std::size_t frame_len = 0;
      config_.esp_cfg.seq = ++cfg_seq_;
      if (encode_packet_frame(config_.esp_cfg, frame, sizeof(frame), frame_len)) {
        (void)serial_.write_bytes(frame, frame_len, 10);
      }
      reconfig_cooldown_cycles_ = 25;
    } else {
      --reconfig_cooldown_cycles_;
    }
  } else {
    reconfig_cooldown_cycles_ = 0;
  }

  apply_telemetry(latest);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type Esp32DriveImuHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!serial_.is_open()) {
    return hardware_interface::return_type::ERROR;
  }
  (void)try_cache_interface_handles();
  if (!send_command(motors_enabled_)) {
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace rocker_bogie_hardware

PLUGINLIB_EXPORT_CLASS(
  rocker_bogie_hardware::Esp32DriveImuHardware, hardware_interface::SystemInterface)
