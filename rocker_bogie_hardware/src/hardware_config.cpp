#include "rocker_bogie_hardware/hardware_config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <unordered_set>

namespace rocker_bogie_hardware
{

namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

std::string to_lower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}

template<typename T>
bool read_six_array(
  const YAML::Node & root, const char * key, T out[NUM_WHEELS], std::string & err)
{
  const YAML::Node node = root[key];
  if (!node || !node.IsSequence() || node.size() != NUM_WHEELS) {
    err = std::string("Parameter '") + key + "' must be a sequence of length 6";
    return false;
  }
  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    const int val = node[i].as<int>();
    if (val < -128 || val > 127) {
      err = std::string("Parameter '") + key + "' element out of int8 range";
      return false;
    }
    out[i] = static_cast<T>(val);
  }
  return true;
}

bool read_three_floats(
  const YAML::Node & root, const char * key, float out[3], std::string & err)
{
  const YAML::Node node = root[key];
  if (!node) {
    return true;  // keep default zeros
  }
  if (!node.IsSequence() || node.size() != 3) {
    err = std::string("Parameter '") + key + "' must be a sequence of length 3";
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    out[i] = node[i].as<float>();
    if (!std::isfinite(out[i])) {
      err = std::string("Parameter '") + key + "' contains non-finite value";
      return false;
    }
  }
  return true;
}

bool parse_imu_type(const std::string & raw, uint8_t & out, std::string & err)
{
  const std::string val = to_lower(raw);
  if (val == "auto") {
    out = IMU_AUTO;
  } else if (val == "mpu6050" || val == "mpu6500" || val == "mpu9250") {
    out = IMU_MPU6050;
  } else if (val == "bno055") {
    out = IMU_BNO055;
  } else if (val == "icm20948") {
    out = IMU_ICM20948;
  } else if (val == "none") {
    out = IMU_NONE;
  } else {
    err = "Unsupported imu_type '" + raw + "' (expected auto, mpu6050, bno055, icm20948, or none)";
    return false;
  }
  return true;
}

struct Quat
{
  double x;
  double y;
  double z;
  double w;
};

Quat rpy_to_quat(double roll, double pitch, double yaw)
{
  const double cr = std::cos(0.5 * roll);
  const double sr = std::sin(0.5 * roll);
  const double cp = std::cos(0.5 * pitch);
  const double sp = std::sin(0.5 * pitch);
  const double cy = std::cos(0.5 * yaw);
  const double sy = std::sin(0.5 * yaw);

  Quat q{};
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

Quat quat_mul(const Quat & a, const Quat & b)
{
  return Quat{
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

Quat quat_conj(const Quat & q)
{
  return Quat{-q.x, -q.y, -q.z, q.w};
}

Quat quat_normalize(const Quat & q)
{
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (n < 1e-12) {
    return Quat{0.0, 0.0, 0.0, 1.0};
  }
  return Quat{q.x / n, q.y / n, q.z / n, q.w / n};
}

void rotate_vec_by_quat(const Quat & q, const float v_in[3], double v_out[3])
{
  // v' = q * (0, v) * conj(q)
  const Quat vq{static_cast<double>(v_in[0]), static_cast<double>(v_in[1]),
    static_cast<double>(v_in[2]), 0.0};
  const Quat r = quat_mul(quat_mul(q, vq), quat_conj(q));
  v_out[0] = r.x;
  v_out[1] = r.y;
  v_out[2] = r.z;
}

}  // namespace

const std::array<std::string, NUM_WHEELS> & expected_wheel_joint_names()
{
  static const std::array<std::string, NUM_WHEELS> names = {
    "front_wheel_joint_left",
    "middle_wheel_joint_left",
    "rear_wheel_joint_left",
    "front_wheel_joint_right",
    "middle_wheel_joint_right",
    "rear_wheel_joint_right"};
  return names;
}

bool is_safe_esp32_s3_gpio(int gpio, std::string & reason)
{
  if (gpio < 0 || gpio > 48) {
    reason = "GPIO " + std::to_string(gpio) + " out of ESP32-S3 range [0, 48]";
    return false;
  }
  if (gpio == 19 || gpio == 20) {
    reason = "GPIO " + std::to_string(gpio) + " is reserved for native USB-CDC (D-/D+)";
    return false;
  }
  if (gpio >= 22 && gpio <= 25) {
    reason = "GPIO " + std::to_string(gpio) + " does not exist on ESP32-S3";
    return false;
  }
  if (gpio >= 26 && gpio <= 37) {
    reason = "GPIO " + std::to_string(gpio) + " is reserved for SPI Flash / Octal PSRAM";
    return false;
  }
  if (gpio == 0 || gpio == 3 || gpio == 45 || gpio == 46) {
    reason = "GPIO " + std::to_string(gpio) + " is a boot strapping pin";
    return false;
  }
  return true;
}

bool validate_esp32_s3_pin_config(const PiToEspConfig & cfg, std::string & error_out)
{
  std::unordered_set<int> used_pins;
  auto check_pin = [&](int pin, const char * label) -> bool {
      std::string reason;
      if (!is_safe_esp32_s3_gpio(pin, reason)) {
        error_out = std::string(label) + ": " + reason;
        return false;
      }
      if (!used_pins.insert(pin).second) {
        error_out = std::string(label) + ": duplicate GPIO " + std::to_string(pin);
        return false;
      }
      return true;
    };

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    if (!check_pin(cfg.pwm_pins[i], "pwm_pins") ||
      !check_pin(cfg.dir_pins[i], "dir_pins") ||
      !check_pin(cfg.enc_a_pins[i], "enc_a_pins") ||
      !check_pin(cfg.enc_b_pins[i], "enc_b_pins"))
    {
      return false;
    }
  }
  if (cfg.imu_type != IMU_NONE) {
    if (!check_pin(cfg.i2c_sda_pin, "i2c_sda_pin") ||
      !check_pin(cfg.i2c_scl_pin, "i2c_scl_pin"))
    {
      return false;
    }
  }
  return true;
}

bool load_hardware_config_from_yaml(
  const std::string & yaml_path, HardwareConfig & out, std::string & error_out)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception & e) {
    error_out = std::string("Failed to load YAML '") + yaml_path + "': " + e.what();
    return false;
  }

  try {
    out = HardwareConfig{};
    std::memset(&out.esp_cfg, 0, sizeof(out.esp_cfg));
    out.esp_cfg.msg_id = MSG_CONFIG;
    out.esp_cfg.protocol_version = PROTOCOL_VERSION;

    if (root["serial_port"]) {
      out.serial_port = root["serial_port"].as<std::string>();
    }
    if (root["baud_rate"]) {
      out.baud_rate = root["baud_rate"].as<int>();
    }
    if (root["handshake_timeout_ms"]) {
      out.handshake_timeout_ms = root["handshake_timeout_ms"].as<int>();
    }
    if (root["max_comm_errors"]) {
      out.max_comm_errors = root["max_comm_errors"].as<int>();
    }

    if (!read_six_array(root, "pwm_pins", out.esp_cfg.pwm_pins, error_out) ||
      !read_six_array(root, "dir_pins", out.esp_cfg.dir_pins, error_out) ||
      !read_six_array(root, "enc_a_pins", out.esp_cfg.enc_a_pins, error_out) ||
      !read_six_array(root, "enc_b_pins", out.esp_cfg.enc_b_pins, error_out) ||
      !read_six_array(root, "motor_dir_sign", out.esp_cfg.motor_dir_sign, error_out) ||
      !read_six_array(root, "encoder_sign", out.esp_cfg.encoder_sign, error_out))
    {
      return false;
    }

    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      if (out.esp_cfg.motor_dir_sign[i] != 1 && out.esp_cfg.motor_dir_sign[i] != -1) {
        error_out = "motor_dir_sign entries must be +1 or -1";
        return false;
      }
      if (out.esp_cfg.encoder_sign[i] != 1 && out.esp_cfg.encoder_sign[i] != -1) {
        error_out = "encoder_sign entries must be +1 or -1";
        return false;
      }
    }

    if (!root["i2c_sda_pin"] || !root["i2c_scl_pin"]) {
      error_out = "Parameters 'i2c_sda_pin' and 'i2c_scl_pin' are required";
      return false;
    }
    out.esp_cfg.i2c_sda_pin = static_cast<int8_t>(root["i2c_sda_pin"].as<int>());
    out.esp_cfg.i2c_scl_pin = static_cast<int8_t>(root["i2c_scl_pin"].as<int>());

    if (!root["ticks_per_rev"]) {
      error_out = "Parameter 'ticks_per_rev' is required";
      return false;
    }
    out.esp_cfg.ticks_per_rev = root["ticks_per_rev"].as<float>();
    if (!std::isfinite(out.esp_cfg.ticks_per_rev) || out.esp_cfg.ticks_per_rev <= 0.0f) {
      error_out = "Parameter 'ticks_per_rev' must be > 0";
      return false;
    }

    out.esp_cfg.kp = root["kp"] ? root["kp"].as<float>() : 0.12f;
    out.esp_cfg.ki = root["ki"] ? root["ki"].as<float>() : 0.35f;
    out.esp_cfg.kd = root["kd"] ? root["kd"].as<float>() : 0.0f;
    out.esp_cfg.kff = root["kff"] ? root["kff"].as<float>() : 0.04f;
    out.esp_cfg.pwm_min_duty = root["pwm_min_duty"] ? root["pwm_min_duty"].as<float>() : 0.0f;
    if (out.esp_cfg.kp < 0.0f || out.esp_cfg.ki < 0.0f || out.esp_cfg.kd < 0.0f ||
      out.esp_cfg.kff < 0.0f || out.esp_cfg.pwm_min_duty < 0.0f ||
      out.esp_cfg.pwm_min_duty > 0.5f)
    {
      error_out = "PID/feedforward gains must be >= 0 and pwm_min_duty in [0.0, 0.5]";
      return false;
    }

    const int timeout_ms = root["cmd_timeout_ms"] ? root["cmd_timeout_ms"].as<int>() : 300;
    if (timeout_ms <= 0 || timeout_ms > 10000) {
      error_out = "cmd_timeout_ms must be in (0, 10000]";
      return false;
    }
    out.esp_cfg.cmd_timeout_ms = static_cast<uint16_t>(timeout_ms);

    if (root["imu_type"]) {
      if (!parse_imu_type(root["imu_type"].as<std::string>(), out.esp_cfg.imu_type, error_out)) {
        return false;
      }
    } else {
      out.esp_cfg.imu_type = IMU_AUTO;
    }

    const int i2c_addr = root["imu_i2c_addr"] ? root["imu_i2c_addr"].as<int>() : 0;
    if (i2c_addr < 0 || i2c_addr > 127) {
      error_out = "imu_i2c_addr must be in [0, 127]";
      return false;
    }
    out.esp_cfg.imu_i2c_addr = static_cast<uint8_t>(i2c_addr);

    if (!read_three_floats(root, "imu_gyro_bias", out.esp_cfg.imu_gyro_bias, error_out) ||
      !read_three_floats(root, "imu_accel_bias", out.esp_cfg.imu_accel_bias, error_out))
    {
      return false;
    }

    if (root["imu_mount_rpy"]) {
      const YAML::Node rpy = root["imu_mount_rpy"];
      if (!rpy.IsSequence() || rpy.size() != 3) {
        error_out = "Parameter 'imu_mount_rpy' must be a sequence of length 3";
        return false;
      }
      for (std::size_t i = 0; i < 3; ++i) {
        out.imu_mount_rpy[i] = rpy[i].as<double>();
      }
    }

    if (!validate_esp32_s3_pin_config(out.esp_cfg, error_out)) {
      return false;
    }
  } catch (const YAML::Exception & e) {
    error_out = std::string("Error parsing YAML '") + yaml_path + "': " + e.what();
    return false;
  }

  return true;
}

double ticks_to_radians(int32_t ticks, double ticks_per_rev)
{
  if (ticks_per_rev <= 0.0) {
    return 0.0;
  }
  return static_cast<double>(ticks) * (kTwoPi / ticks_per_rev);
}

void apply_imu_mount_rotation(
  const std::array<double, 3> & imu_mount_rpy,
  const float q_pcb_in[4],
  const float gyro_pcb_in[3],
  const float accel_pcb_in[3],
  double q_link_out[4],
  double gyro_link_out[3],
  double accel_link_out[3])
{
  const Quat q_pcb_in_link =
    rpy_to_quat(imu_mount_rpy[0], imu_mount_rpy[1], imu_mount_rpy[2]);
  const Quat q_world_pcb = quat_normalize(
    Quat{static_cast<double>(q_pcb_in[0]), static_cast<double>(q_pcb_in[1]),
      static_cast<double>(q_pcb_in[2]), static_cast<double>(q_pcb_in[3])});
  const Quat q_world_link = quat_normalize(quat_mul(q_world_pcb, quat_conj(q_pcb_in_link)));

  q_link_out[0] = q_world_link.x;
  q_link_out[1] = q_world_link.y;
  q_link_out[2] = q_world_link.z;
  q_link_out[3] = q_world_link.w;

  rotate_vec_by_quat(q_pcb_in_link, gyro_pcb_in, gyro_link_out);
  rotate_vec_by_quat(q_pcb_in_link, accel_pcb_in, accel_link_out);
}

}  // namespace rocker_bogie_hardware
