#include "rocker_bogie_hardware/st3215_steering_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rocker_bogie_hardware
{
namespace
{
constexpr double TWO_PI = 2.0 * M_PI;
const rclcpp::Logger LOGGER = rclcpp::get_logger("St3215SteeringHardware");
}  // namespace

namespace st3215
{

uint16_t rad_to_ticks(double rad, int center_tick, int sign)
{
  const double ticks_f =
    static_cast<double>(center_tick) +
    static_cast<double>(sign) * (rad / TWO_PI) * static_cast<double>(TICKS_PER_REV);
  const long rounded = std::lround(ticks_f);
  return static_cast<uint16_t>(std::clamp<long>(rounded, 0L, 4095L));
}

double ticks_to_rad(uint16_t ticks, int center_tick, int sign)
{
  const double diff = static_cast<double>(static_cast<int>(ticks) - center_tick);
  return static_cast<double>(sign) * (diff / static_cast<double>(TICKS_PER_REV)) * TWO_PI;
}

uint8_t checksum(const uint8_t * data, std::size_t len)
{
  uint32_t sum = 0;
  for (std::size_t i = 0; i < len; ++i) {
    sum += data[i];
  }
  return static_cast<uint8_t>(~(sum & 0xFFu) & 0xFFu);
}

std::vector<uint8_t> build_write_byte_packet(uint8_t id, uint8_t reg, uint8_t value)
{
  std::vector<uint8_t> pkt{0xFF, 0xFF, id, 0x04, 0x03, reg, value, 0x00};
  pkt.back() = checksum(&pkt[2], pkt.size() - 3);
  return pkt;
}

std::vector<uint8_t> build_read_packet(uint8_t id, uint8_t reg, uint8_t read_len)
{
  std::vector<uint8_t> pkt{0xFF, 0xFF, id, 0x04, 0x02, reg, read_len, 0x00};
  pkt.back() = checksum(&pkt[2], pkt.size() - 3);
  return pkt;
}

std::vector<uint8_t> build_sync_write_pos_speed(
  const std::array<uint8_t, 4> & ids,
  const std::array<uint16_t, 4> & ticks,
  uint16_t speed_ticks_per_sec)
{
  // Sync Write (0x83) starting at REG_GOAL_POSITION (0x2A), 6 bytes per servo:
  // [pos_L, pos_H, time_L=0, time_H=0, speed_L, speed_H]
  constexpr uint8_t per_servo_len = 6;
  constexpr uint8_t pkt_len = static_cast<uint8_t>((per_servo_len + 1) * 4 + 4);
  std::vector<uint8_t> pkt{0xFF, 0xFF, 0xFE, pkt_len, 0x83, REG_GOAL_POSITION, per_servo_len};
  pkt.reserve(4 + pkt_len);

  const uint8_t spd_l = static_cast<uint8_t>(speed_ticks_per_sec & 0xFFu);
  const uint8_t spd_h = static_cast<uint8_t>((speed_ticks_per_sec >> 8) & 0xFFu);

  for (std::size_t i = 0; i < 4; ++i) {
    pkt.push_back(ids[i]);
    pkt.push_back(static_cast<uint8_t>(ticks[i] & 0xFFu));
    pkt.push_back(static_cast<uint8_t>((ticks[i] >> 8) & 0xFFu));
    pkt.push_back(0x00);
    pkt.push_back(0x00);
    pkt.push_back(spd_l);
    pkt.push_back(spd_h);
  }
  pkt.push_back(checksum(&pkt[2], pkt.size() - 2));
  return pkt;
}

bool parse_status_packet(
  const uint8_t * buf,
  std::size_t len,
  uint8_t expected_id,
  std::vector<uint8_t> & params_out)
{
  params_out.clear();
  for (std::size_t i = 0; i + 5 < len; ++i) {
    if (buf[i] != 0xFF || buf[i + 1] != 0xFF) {
      continue;
    }
    const uint8_t id = buf[i + 2];
    const uint8_t pkt_len = buf[i + 3];
    if (pkt_len < 2) {
      continue;
    }
    const std::size_t total_len = static_cast<std::size_t>(pkt_len) + 4;
    if (i + total_len > len) {
      continue;
    }
    const uint8_t expected_chk = checksum(&buf[i + 2], total_len - 3);
    if (buf[i + total_len - 1] != expected_chk) {
      continue;
    }
    if (id != expected_id) {
      continue;
    }
    const std::size_t param_count = static_cast<std::size_t>(pkt_len) - 2;
    params_out.assign(&buf[i + 5], &buf[i + 5 + param_count]);
    return true;
  }
  return false;
}

}  // namespace st3215

bool load_st3215_config(const std::string & yaml_path, St3215Config & out, std::string & error_out)
{
  try {
    YAML::Node root = YAML::LoadFile(yaml_path);
    YAML::Node node = root["st3215_steering"] ? root["st3215_steering"] : root;

    if (node["serial_port"]) {
      out.serial_port = node["serial_port"].as<std::string>();
    }
    if (node["baud_rate"]) {
      out.baud_rate = node["baud_rate"].as<int>();
    }
    if (node["speed_ticks_per_sec"]) {
      out.speed_ticks_per_sec = static_cast<uint16_t>(node["speed_ticks_per_sec"].as<int>());
    }
    if (node["read_timeout_ms"]) {
      out.read_timeout_ms = node["read_timeout_ms"].as<int>();
    }
    if (node["read_feedback_divider"]) {
      out.read_feedback_divider = std::max(1, node["read_feedback_divider"].as<int>());
    }
    if (node["servo_ids"]) {
      auto ids = node["servo_ids"].as<std::vector<int>>();
      if (ids.size() != 4) {
        error_out = "servo_ids must have 4 entries";
        return false;
      }
      for (std::size_t i = 0; i < 4; ++i) {
        out.servo_ids[i] = static_cast<uint8_t>(ids[i]);
      }
    }
    if (node["center_ticks"]) {
      auto centers = node["center_ticks"].as<std::vector<int>>();
      if (centers.size() != 4) {
        error_out = "center_ticks must have 4 entries";
        return false;
      }
      for (std::size_t i = 0; i < 4; ++i) {
        out.center_ticks[i] = centers[i];
      }
    }
    if (node["direction_signs"]) {
      auto signs = node["direction_signs"].as<std::vector<int>>();
      if (signs.size() != 4) {
        error_out = "direction_signs must have 4 entries";
        return false;
      }
      for (std::size_t i = 0; i < 4; ++i) {
        out.direction_signs[i] = signs[i] >= 0 ? 1 : -1;
      }
    }
    return true;
  } catch (const std::exception & ex) {
    error_out = std::string("Failed to load ST3215 YAML '") + yaml_path + "': " + ex.what();
    return false;
  }
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto it = info_.hardware_parameters.find("config_file");
  if (it == info_.hardware_parameters.end() || it->second.empty()) {
    RCLCPP_ERROR(LOGGER, "Missing required hardware parameter 'config_file'");
    return hardware_interface::CallbackReturn::ERROR;
  }

  std::string err;
  if (!load_st3215_config(it->second, config_, err)) {
    RCLCPP_ERROR(LOGGER, "%s", err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != 4) {
    RCLCPP_ERROR(LOGGER, "Expected 4 steering joints, got %zu", info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < 4; ++i) {
    joint_names_[i] = info_.joints[i].name;
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_configure(
  const rclcpp_lifecycle::State &)
{
  std::string err;
  if (!serial_.open(config_.serial_port, config_.baud_rate, err)) {
    RCLCPP_ERROR(LOGGER, "%s", err.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (std::size_t i = 0; i < 4; ++i) {
    double rad = 0.0;
    if (read_servo_position(i, rad)) {
      state_pos_[i] = rad;
    } else {
      RCLCPP_WARN(
        LOGGER, "No initial feedback from servo ID %u (%s); defaulting to 0.0 rad",
        config_.servo_ids[i], joint_names_[i].c_str());
      state_pos_[i] = 0.0;
    }
    cmd_pos_[i] = state_pos_[i];
  }

  RCLCPP_INFO(
    LOGGER, "Configured ST3215 steering bus on %s (%d baud)",
    config_.serial_port.c_str(), config_.baud_rate);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  serial_.close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  for (std::size_t i = 0; i < 4; ++i) {
    cmd_pos_[i] = state_pos_[i];
    set_state(joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION, state_pos_[i]);
    set_command(joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION, cmd_pos_[i]);
  }
  set_torque_all(true);
  active_ = true;
  read_cycle_count_ = 0;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  set_torque_all(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  if (serial_.is_open()) {
    set_torque_all(false);
    serial_.close();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn St3215SteeringHardware::on_error(
  const rclcpp_lifecycle::State &)
{
  active_ = false;
  serial_.close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type St3215SteeringHardware::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!serial_.is_open()) {
    return hardware_interface::return_type::ERROR;
  }

  if ((read_cycle_count_++ % config_.read_feedback_divider) == 0) {
    for (std::size_t i = 0; i < 4; ++i) {
      double rad = state_pos_[i];
      if (read_servo_position(i, rad)) {
        state_pos_[i] = rad;
      }
      set_state(joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION, state_pos_[i]);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type St3215SteeringHardware::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!serial_.is_open()) {
    return hardware_interface::return_type::ERROR;
  }
  if (!active_) {
    return hardware_interface::return_type::OK;
  }

  std::array<uint16_t, 4> ticks{};
  for (std::size_t i = 0; i < 4; ++i) {
    cmd_pos_[i] = get_command(joint_names_[i] + "/" + hardware_interface::HW_IF_POSITION);
    ticks[i] = st3215::rad_to_ticks(
      cmd_pos_[i], config_.center_ticks[i], config_.direction_signs[i]);
  }

  const auto pkt = st3215::build_sync_write_pos_speed(
    config_.servo_ids, ticks, config_.speed_ticks_per_sec);
  return serial_.write_bytes(pkt.data(), pkt.size(), 10)
    ? hardware_interface::return_type::OK
    : hardware_interface::return_type::ERROR;
}

bool St3215SteeringHardware::read_servo_position(std::size_t index, double & rad_out)
{
  const uint8_t id = config_.servo_ids[index];
  const auto req = st3215::build_read_packet(id, st3215::REG_PRESENT_POSITION, 2);
  serial_.flush();
  if (!serial_.write_bytes(req.data(), req.size(), 5)) {
    return false;
  }

  uint8_t rx_buf[32]{};
  const std::size_t n = serial_.read_bytes(rx_buf, sizeof(rx_buf), config_.read_timeout_ms);
  std::vector<uint8_t> params;
  if (!st3215::parse_status_packet(rx_buf, n, id, params) || params.size() < 2) {
    return false;
  }
  const uint16_t ticks =
    static_cast<uint16_t>(params[0]) | (static_cast<uint16_t>(params[1]) << 8);
  rad_out = st3215::ticks_to_rad(
    ticks, config_.center_ticks[index], config_.direction_signs[index]);
  return true;
}

void St3215SteeringHardware::set_torque_all(bool enable)
{
  const uint8_t val = enable ? 1 : 0;
  for (uint8_t id : config_.servo_ids) {
    const auto pkt = st3215::build_write_byte_packet(id, st3215::REG_TORQUE_ENABLE, val);
    (void)serial_.write_bytes(pkt.data(), pkt.size(), 5);
  }
}

}  // namespace rocker_bogie_hardware

PLUGINLIB_EXPORT_CLASS(
  rocker_bogie_hardware::St3215SteeringHardware,
  hardware_interface::SystemInterface)
