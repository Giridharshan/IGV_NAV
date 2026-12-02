#pragma once

#include <cstdint>

#include "protocol.hpp"

namespace esp32_firmware
{

struct ImuSample
{
  bool valid = false;
  float quat[4]{0.0f, 0.0f, 0.0f, 1.0f};  // x, y, z, w
  float gyro[3]{0.0f, 0.0f, 0.0f};        // rad/s
  float accel[3]{0.0f, 0.0f, 0.0f};       // m/s^2
};

class ImuManager
{
public:
  bool configure(const PiToEspConfig & cfg);
  bool read(float dt_s, ImuSample & out);

  uint8_t detected_type() const { return detected_type_; }
  uint8_t detected_addr() const { return detected_addr_; }

private:
  bool init_mpu6050(uint8_t addr);
  bool read_mpu6050(float accel[3], float gyro[3]);
  void madgwick_update_imu(float gx, float gy, float gz, float ax, float ay, float az, float dt_s);

  bool wire_started_ = false;
  uint8_t detected_type_ = IMU_NONE;
  uint8_t detected_addr_ = 0;

  float gyro_bias_[3]{0.0f, 0.0f, 0.0f};
  float accel_bias_[3]{0.0f, 0.0f, 0.0f};

  // Madgwick quaternion state stored as (w, x, y, z) internally
  float q0_ = 1.0f;
  float q1_ = 0.0f;
  float q2_ = 0.0f;
  float q3_ = 0.0f;
};

}  // namespace esp32_firmware
