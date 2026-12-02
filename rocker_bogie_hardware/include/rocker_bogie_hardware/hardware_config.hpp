#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "rocker_bogie_hardware/protocol.hpp"

namespace rocker_bogie_hardware
{

struct HardwareConfig
{
  std::string serial_port = "/dev/ttyACM0";
  int baud_rate = 921600;
  int handshake_timeout_ms = 2000;
  int max_comm_errors = 10;

  std::array<double, 3> imu_mount_rpy = {0.0, 0.0, 0.0};
  PiToEspConfig esp_cfg{};
};

/// Returns canonical wheel joint names in the exact protocol index order [FL, ML, RL, FR, MR, RR].
const std::array<std::string, NUM_WHEELS> & expected_wheel_joint_names();

/// Validates whether an ESP32-S3 GPIO number is safe for motor/encoder/I2C use.
bool is_safe_esp32_s3_gpio(int gpio, std::string & reason);

/// Validates all pin assignments inside `cfg` (bounds, reserved pins, duplicates).
bool validate_esp32_s3_pin_config(const PiToEspConfig & cfg, std::string & error_out);

/// Parses `esp32_hardware_params.yaml` into `out` and validates all fields.
bool load_hardware_config_from_yaml(
  const std::string & yaml_path, HardwareConfig & out, std::string & error_out);

/// Converts signed cumulative ticks to joint angle [rad].
double ticks_to_radians(int32_t ticks, double ticks_per_rev);

/// Transforms IMU quaternion [x,y,z,w], gyro [rad/s], and accel [m/s^2] from PCB frame to imu_link.
/// `imu_mount_rpy` is [roll, pitch, yaw] [rad] of the IMU PCB relative to imu_link.
void apply_imu_mount_rotation(
  const std::array<double, 3> & imu_mount_rpy,
  const float q_pcb_in[4],
  const float gyro_pcb_in[3],
  const float accel_pcb_in[3],
  double q_link_out[4],
  double gyro_link_out[3],
  double accel_link_out[3]);

}  // namespace rocker_bogie_hardware
