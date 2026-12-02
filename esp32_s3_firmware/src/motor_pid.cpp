#include "motor_pid.hpp"

#include <Arduino.h>

#include <algorithm>
#include <cmath>

namespace esp32_firmware
{

namespace
{

constexpr int kPwmFreqHz = 20000;
constexpr int kPwmResolutionBits = 10;
constexpr int kPwmMaxCount = (1 << kPwmResolutionBits) - 1;  // 1023
constexpr float kZeroTargetDeadbandRadS = 0.01f;

}  // namespace

void MotorPidBank::detach_all()
{
  if (!configured_) {
    return;
  }
  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    ledcWrite(static_cast<uint8_t>(i), 0);
    if (pwm_pins_[i] >= 0) {
      ledcDetachPin(pwm_pins_[i]);
      pinMode(pwm_pins_[i], INPUT);
    }
    if (dir_pins_[i] >= 0) {
      digitalWrite(dir_pins_[i], LOW);
      pinMode(dir_pins_[i], INPUT);
    }
    pwm_pins_[i] = -1;
    dir_pins_[i] = -1;
  }
  configured_ = false;
}

void MotorPidBank::configure(const PiToEspConfig & cfg)
{
  detach_all();

  kp_ = cfg.kp;
  ki_ = cfg.ki;
  kd_ = cfg.kd;
  kff_ = cfg.kff;
  pwm_min_duty_ = cfg.pwm_min_duty;

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    pwm_pins_[i] = cfg.pwm_pins[i];
    dir_pins_[i] = cfg.dir_pins[i];
    dir_signs_[i] = cfg.motor_dir_sign[i];
    integral_[i] = 0.0f;
    prev_meas_[i] = 0.0f;

    pinMode(dir_pins_[i], OUTPUT);
    digitalWrite(dir_pins_[i], LOW);

    ledcSetup(static_cast<uint8_t>(i), kPwmFreqHz, kPwmResolutionBits);
    ledcAttachPin(pwm_pins_[i], static_cast<uint8_t>(i));
    ledcWrite(static_cast<uint8_t>(i), 0);
  }

  configured_ = true;
}

void MotorPidBank::write_motor(std::size_t idx, float signed_duty)
{
  const float directed = signed_duty * static_cast<float>(dir_signs_[idx]);
  digitalWrite(dir_pins_[idx], (directed >= 0.0f) ? HIGH : LOW);
  const float mag = std::clamp(std::fabs(directed), 0.0f, 1.0f);
  const uint32_t counts = static_cast<uint32_t>(std::lround(mag * static_cast<float>(kPwmMaxCount)));
  ledcWrite(static_cast<uint8_t>(idx), counts);
}

void MotorPidBank::stop_all()
{
  if (!configured_) {
    return;
  }
  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    integral_[i] = 0.0f;
    prev_meas_[i] = 0.0f;
    ledcWrite(static_cast<uint8_t>(i), 0);
  }
}

void MotorPidBank::update(
  float dt_s,
  const float target_vel_rad_s[NUM_WHEELS],
  const float measured_vel_rad_s[NUM_WHEELS],
  bool motors_enabled)
{
  if (!configured_) {
    return;
  }
  if (!motors_enabled || dt_s <= 0.0f) {
    stop_all();
    return;
  }

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    const float target = std::isfinite(target_vel_rad_s[i]) ? target_vel_rad_s[i] : 0.0f;
    const float meas = std::isfinite(measured_vel_rad_s[i]) ? measured_vel_rad_s[i] : 0.0f;

    if (std::fabs(target) < kZeroTargetDeadbandRadS) {
      integral_[i] = 0.0f;
      prev_meas_[i] = meas;
      write_motor(i, 0.0f);
      continue;
    }

    const float err = target - meas;
    const float d_meas = (meas - prev_meas_[i]) / dt_s;
    prev_meas_[i] = meas;

    if (ki_ > 0.0f) {
      integral_[i] += err * dt_s;
      const float max_i = 1.0f / ki_;
      integral_[i] = std::clamp(integral_[i], -max_i, max_i);
    } else {
      integral_[i] = 0.0f;
    }

    float duty = kff_ * target + kp_ * err + ki_ * integral_[i] - kd_ * d_meas;

    if (pwm_min_duty_ > 0.0f && std::fabs(duty) > 1e-4f) {
      const float sign = (duty >= 0.0f) ? 1.0f : -1.0f;
      duty = sign * std::min(1.0f, std::fabs(duty) + pwm_min_duty_);
    }

    duty = std::clamp(duty, -1.0f, 1.0f);
    write_motor(i, duty);
  }
}

}  // namespace esp32_firmware
