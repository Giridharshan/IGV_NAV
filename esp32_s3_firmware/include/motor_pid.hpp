#pragma once

#include <cstdint>

#include "protocol.hpp"

namespace esp32_firmware
{

class MotorPidBank
{
public:
  void configure(const PiToEspConfig & cfg);
  void stop_all();
  void update(
    float dt_s,
    const float target_vel_rad_s[NUM_WHEELS],
    const float measured_vel_rad_s[NUM_WHEELS],
    bool motors_enabled);

private:
  void detach_all();
  void write_motor(std::size_t idx, float signed_duty);

  bool configured_ = false;
  int8_t pwm_pins_[NUM_WHEELS]{-1, -1, -1, -1, -1, -1};
  int8_t dir_pins_[NUM_WHEELS]{-1, -1, -1, -1, -1, -1};
  int8_t dir_signs_[NUM_WHEELS]{1, 1, 1, 1, 1, 1};

  float kp_ = 0.12f;
  float ki_ = 0.35f;
  float kd_ = 0.002f;
  float kff_ = 0.04f;
  float pwm_min_duty_ = 0.0f;

  float integral_[NUM_WHEELS]{};
  float prev_meas_[NUM_WHEELS]{};
};

}  // namespace esp32_firmware
