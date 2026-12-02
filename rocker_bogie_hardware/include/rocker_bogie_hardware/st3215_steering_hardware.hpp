#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rocker_bogie_hardware/serial_port.hpp"

namespace rocker_bogie_hardware
{

struct St3215Config
{
  std::string serial_port = "/dev/servo_bus";
  int baud_rate = 1000000;
  std::array<uint8_t, 4> servo_ids{1, 2, 3, 4};
  std::array<int, 4> center_ticks{2048, 2048, 2048, 2048};
  std::array<int, 4> direction_signs{1, 1, 1, 1};
  uint16_t speed_ticks_per_sec = 2400;
  int read_timeout_ms = 5;
  int read_feedback_divider = 2;
};

namespace st3215
{
constexpr uint16_t TICKS_PER_REV = 4096;
constexpr uint8_t REG_TORQUE_ENABLE = 0x28;
constexpr uint8_t REG_GOAL_POSITION = 0x2A;
constexpr uint8_t REG_PRESENT_POSITION = 0x38;

uint16_t rad_to_ticks(double rad, int center_tick, int sign);
double ticks_to_rad(uint16_t ticks, int center_tick, int sign);
uint8_t checksum(const uint8_t * data, std::size_t len);

std::vector<uint8_t> build_write_byte_packet(uint8_t id, uint8_t reg, uint8_t value);
std::vector<uint8_t> build_read_packet(uint8_t id, uint8_t reg, uint8_t read_len);
std::vector<uint8_t> build_sync_write_pos_speed(
  const std::array<uint8_t, 4> & ids,
  const std::array<uint16_t, 4> & ticks,
  uint16_t speed_ticks_per_sec);

bool parse_status_packet(
  const uint8_t * buf,
  std::size_t len,
  uint8_t expected_id,
  std::vector<uint8_t> & params_out);
}  // namespace st3215

bool load_st3215_config(const std::string & yaml_path, St3215Config & out, std::string & error_out);

class St3215SteeringHardware : public hardware_interface::SystemInterface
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
  bool read_servo_position(std::size_t index, double & rad_out);
  void set_torque_all(bool enable);

  St3215Config config_;
  SerialPort serial_;
  std::array<std::string, 4> joint_names_{
    "front_steer_joint_left",
    "rear_steer_joint_left",
    "front_steer_joint_right",
    "rear_steer_joint_right"};
  std::array<double, 4> cmd_pos_{0.0, 0.0, 0.0, 0.0};
  std::array<double, 4> state_pos_{0.0, 0.0, 0.0, 0.0};
  int read_cycle_count_ = 0;
  bool active_ = false;
};

}  // namespace rocker_bogie_hardware
