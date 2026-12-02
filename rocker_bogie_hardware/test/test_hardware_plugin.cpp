#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_component_params.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rocker_bogie_hardware/esp32_drive_imu_hardware.hpp"
#include "rocker_bogie_hardware/hardware_config.hpp"
#include "rocker_bogie_hardware/protocol.hpp"

namespace rocker_bogie_hardware
{
namespace
{

hardware_interface::HardwareInfo make_test_hardware_info(const std::string & yaml_path)
{
  hardware_interface::HardwareInfo info;
  info.name = "Esp32DriveImuSystem";
  info.type = "system";
  info.hardware_plugin_name = "rocker_bogie_hardware/Esp32DriveImuHardware";
  info.hardware_parameters["config_file"] = yaml_path;

  for (const auto & name : expected_wheel_joint_names()) {
    hardware_interface::ComponentInfo j;
    j.name = name;
    j.type = "joint";

    hardware_interface::InterfaceInfo cmd_vel;
    cmd_vel.name = hardware_interface::HW_IF_VELOCITY;
    j.command_interfaces.push_back(cmd_vel);

    hardware_interface::InterfaceInfo state_pos;
    state_pos.name = hardware_interface::HW_IF_POSITION;
    j.state_interfaces.push_back(state_pos);

    hardware_interface::InterfaceInfo state_vel;
    state_vel.name = hardware_interface::HW_IF_VELOCITY;
    j.state_interfaces.push_back(state_vel);

    info.joints.push_back(j);
  }

  hardware_interface::ComponentInfo imu;
  imu.name = "imu_sensor";
  imu.type = "sensor";
  const std::vector<std::string> suffixes = {
    "orientation.x", "orientation.y", "orientation.z", "orientation.w",
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"
  };
  for (const auto & s : suffixes) {
    hardware_interface::InterfaceInfo iface;
    iface.name = s;
    imu.state_interfaces.push_back(iface);
  }
  info.sensors.push_back(imu);

  return info;
}

TEST(HardwarePluginTest, FullPtyHandshakeCommandAndTelemetry)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  int master_fd = -1;
  int slave_fd = -1;
  char slave_name[128]{};
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr), 0);

  const std::string yaml_path = "/tmp/test_hw_plugin_params.yaml";
  {
    std::ofstream out(yaml_path);
    out << "serial_port: " << slave_name << "\n"
        << "baud_rate: 921600\n"
        << "handshake_timeout_ms: 1500\n"
        << "max_comm_errors: 10\n"
        << "pwm_pins: [4, 5, 6, 7, 15, 16]\n"
        << "dir_pins: [17, 18, 8, 9, 10, 11]\n"
        << "enc_a_pins: [1, 41, 39, 38, 13, 21]\n"
        << "enc_b_pins: [2, 42, 40, 12, 14, 47]\n"
        << "i2c_sda_pin: 43\n"
        << "i2c_scl_pin: 44\n"
        << "ticks_per_rev: 1000.0\n"
        << "motor_dir_sign: [1, 1, 1, -1, -1, -1]\n"
        << "encoder_sign: [1, 1, 1, -1, -1, -1]\n"
        << "kp: 0.25\n"
        << "ki: 0.40\n"
        << "kd: 0.01\n"
        << "kff: 0.05\n"
        << "pwm_min_duty: 0.05\n"
        << "cmd_timeout_ms: 300\n"
        << "imu_type: mpu6050\n"
        << "imu_i2c_addr: 104\n";
  }

  std::atomic<bool> stop_emu{false};
  std::atomic<bool> got_config{false};
  std::atomic<bool> got_enable_cmd{false};
  std::atomic<float> last_cmd_vel_0{0.0f};
  uint32_t expected_crc32 = 0;

  std::thread esp_emu([&]() {
    uint8_t rx_buf[MAX_COBS_FRAME_SIZE]{};
    std::size_t rx_len = 0;
    uint32_t active_crc32 = 0;
    bool configured = false;

    while (!stop_emu.load()) {
      uint8_t ch = 0;
      const ssize_t n = ::read(master_fd, &ch, 1);
      if (n <= 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      if (ch == 0x00) {
        if (rx_len > 0) {
          uint8_t dec[MAX_RAW_PACKET_SIZE]{};
          const std::size_t dec_len = cobs_decode(rx_buf, rx_len, dec);
          if (dec_len >= 3 && verify_packet_crc(dec, dec_len)) {
            if (dec_len == sizeof(PiToEspConfig) && dec[0] == MSG_CONFIG) {
              PiToEspConfig cfg{};
              std::memcpy(&cfg, dec, sizeof(cfg));
              active_crc32 = compute_config_crc32(cfg);
              expected_crc32 = active_crc32;
              configured = true;
              got_config = true;

              EspToPiConfigAck ack{};
              ack.msg_id = MSG_CONFIG_ACK;
              ack.status = ACK_OK;
              ack.seq_ack = cfg.seq;
              ack.config_crc32 = active_crc32;
              ack.detected_imu_type = IMU_MPU6050;
              ack.detected_imu_addr = 0x68;
              uint8_t frame[MAX_COBS_FRAME_SIZE]{};
              std::size_t flen = 0;
              if (encode_packet_frame(ack, frame, sizeof(frame), flen)) {
                (void)::write(master_fd, frame, flen);
              }
            } else if (dec_len == sizeof(PiToEspCommand) && dec[0] == MSG_COMMAND) {
              PiToEspCommand cmd{};
              std::memcpy(&cmd, dec, sizeof(cmd));
              if ((cmd.flags & CMD_FLAG_ENABLE_MOTORS) != 0) {
                got_enable_cmd = true;
                last_cmd_vel_0 = cmd.target_vel_rad_s[0];
              }

              EspToPiTelemetry telem{};
              telem.msg_id = MSG_TELEMETRY;
              telem.status_flags = configured ? TELEM_FLAG_CONFIGURED : 0;
              if ((cmd.flags & CMD_FLAG_ENABLE_MOTORS) != 0) {
                telem.status_flags |= TELEM_FLAG_MOTORS_ENABLED;
              }
              telem.status_flags |= TELEM_FLAG_IMU_OK;
              telem.seq_ack = cmd.seq;
              telem.active_config_crc32 = active_crc32;
              telem.encoder_ticks[0] = 500;
              telem.wheel_vel_rad_s[0] = cmd.target_vel_rad_s[0];
              telem.imu_quat[3] = 1.0f;
              telem.imu_gyro[2] = 0.25f;
              telem.imu_accel[2] = 9.81f;
              uint8_t frame[MAX_COBS_FRAME_SIZE]{};
              std::size_t flen = 0;
              if (encode_packet_frame(telem, frame, sizeof(frame), flen)) {
                (void)::write(master_fd, frame, flen);
              }
            }
          }
          rx_len = 0;
        }
      } else if (rx_len < MAX_COBS_FRAME_SIZE) {
        rx_buf[rx_len++] = ch;
      } else {
        rx_len = 0;
      }
    }
  });

  Esp32DriveImuHardware hw;
  hardware_interface::HardwareComponentParams params;
  params.hardware_info = make_test_hardware_info(yaml_path);
  params.logger = rclcpp::get_logger("test_hw_plugin");
  params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);

  ASSERT_EQ(hw.init(params), hardware_interface::CallbackReturn::SUCCESS);

  const rclcpp_lifecycle::State unconfigured(0, "unconfigured");
  const rclcpp_lifecycle::State inactive(1, "inactive");
  const rclcpp_lifecycle::State active(2, "active");

  ASSERT_EQ(hw.on_configure(unconfigured), hardware_interface::CallbackReturn::SUCCESS);
  EXPECT_TRUE(got_config.load());
  EXPECT_NE(expected_crc32, 0u);

  (void)hw.on_export_state_interfaces();
  (void)hw.on_export_command_interfaces();

  ASSERT_EQ(hw.on_activate(inactive), hardware_interface::CallbackReturn::SUCCESS);
  hw.set_command<double>("front_wheel_joint_left/velocity", 2.5);

  const rclcpp::Time now(0, 0, RCL_STEADY_TIME);
  const rclcpp::Duration dt = rclcpp::Duration::from_seconds(0.01);
  ASSERT_EQ(hw.write(now, dt), hardware_interface::return_type::OK);

  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  ASSERT_EQ(hw.read(now, dt), hardware_interface::return_type::OK);

  EXPECT_TRUE(got_enable_cmd.load());
  EXPECT_NEAR(last_cmd_vel_0.load(), 2.5f, 1e-4f);
  EXPECT_NEAR(hw.get_state<double>("front_wheel_joint_left/position"), M_PI, 1e-5);
  EXPECT_NEAR(hw.get_state<double>("front_wheel_joint_left/velocity"), 2.5, 1e-4);
  EXPECT_NEAR(hw.get_state<double>("imu_sensor/orientation.w"), 1.0, 1e-5);
  EXPECT_NEAR(hw.get_state<double>("imu_sensor/angular_velocity.z"), 0.25, 1e-4);
  EXPECT_NEAR(hw.get_state<double>("imu_sensor/linear_acceleration.z"), 9.81, 1e-4);

  ASSERT_EQ(hw.on_deactivate(active), hardware_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(hw.on_cleanup(inactive), hardware_interface::CallbackReturn::SUCCESS);

  stop_emu = true;
  ::close(slave_fd);
  ::close(master_fd);
  esp_emu.join();
  std::remove(yaml_path.c_str());
}

}  // namespace
}  // namespace rocker_bogie_hardware
