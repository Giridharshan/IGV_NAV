#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rocker_bogie_hardware/hardware_config.hpp"
#include "rocker_bogie_hardware/protocol.hpp"
#include "rocker_bogie_hardware/serial_port.hpp"

namespace rocker_bogie_hardware
{

class Esp32DriveImuHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool send_config_and_wait_ack();
  bool send_command(bool enable_motors);
  bool try_cache_interface_handles();
  void apply_telemetry(const EspToPiTelemetry & telem);

  HardwareConfig config_;
  uint32_t expected_config_crc32_ = 0;
  SerialPort serial_;

  std::string imu_sensor_name_ = "imu_sensor";
  bool handles_cached_ = false;

  std::array<hardware_interface::CommandInterface::SharedPtr, NUM_WHEELS> wheel_vel_cmds_;
  std::array<hardware_interface::StateInterface::SharedPtr, NUM_WHEELS> wheel_pos_states_;
  std::array<hardware_interface::StateInterface::SharedPtr, NUM_WHEELS> wheel_vel_states_;
  std::array<hardware_interface::StateInterface::SharedPtr, 10> imu_states_;

  bool motors_enabled_ = false;
  uint16_t cmd_seq_ = 0;
  uint16_t cfg_seq_ = 0;
  int consecutive_comm_errors_ = 0;
  bool seen_first_telemetry_ = false;
  int reconfig_cooldown_cycles_ = 0;
};

}  // namespace rocker_bogie_hardware
