#include "imu_manager.hpp"

#include <Adafruit_BNO055.h>
#include <Arduino.h>
#include <ICM20948_WE.h>
#include <Wire.h>

#include <cmath>
#include <memory>

namespace esp32_firmware
{

namespace
{

constexpr uint32_t kI2cFreqHz = 400000;
constexpr float kGravityMs2 = 9.80665f;
constexpr float kDegToRad = 0.017453292519943295f;
constexpr float kMadgwickBeta = 0.1f;

// Direct register support for MPU6050 (0x68), MPU6500 (0x70), MPU9250 (0x71)
constexpr uint8_t kMpuRegPwrMgmt1 = 0x6B;
constexpr uint8_t kMpuRegGyroConfig = 0x1B;
constexpr uint8_t kMpuRegAccelConfig = 0x1C;
constexpr uint8_t kMpuRegAccelXoutH = 0x3B;
constexpr uint8_t kMpuRegWhoAmI = 0x75;
constexpr float kMpuAccelScale4g = kGravityMs2 / 8192.0f;       // +/- 4g
constexpr float kMpuGyroScale500dps = kDegToRad / 65.5f;        // +/- 500 dps

// BNO055 chip ID register
constexpr uint8_t kBnoRegChipId = 0x00;
constexpr uint8_t kBnoChipIdVal = 0xA0;

// ICM20948 WHO_AM_I register (Bank 0)
constexpr uint8_t kIcmRegBankSel = 0x7F;
constexpr uint8_t kIcmRegWhoAmI = 0x00;
constexpr uint8_t kIcmWhoAmIVal = 0xEA;

std::unique_ptr<Adafruit_BNO055> g_bno055;
std::unique_ptr<ICM20948_WE> g_icm20948;

bool i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t * buf, std::size_t len)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  const std::size_t got = Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len), 1);
  if (got != len) {
    return false;
  }
  for (std::size_t i = 0; i < len; ++i) {
    buf[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t val)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool is_mpu_who_am_i(uint8_t who)
{
  return who == 0x68 || who == 0x70 || who == 0x71 || who == 0x73;
}

}  // namespace

bool ImuManager::init_mpu6050(uint8_t addr)
{
  uint8_t who = 0;
  if (!i2c_read_reg(addr, kMpuRegWhoAmI, &who, 1) || !is_mpu_who_am_i(who)) {
    return false;
  }
  // Wake up & select PLL with X-axis gyro reference
  if (!i2c_write_reg(addr, kMpuRegPwrMgmt1, 0x01)) {
    return false;
  }
  delay(10);
  // Gyro +/- 500 dps (0x08), Accel +/- 4g (0x08)
  if (!i2c_write_reg(addr, kMpuRegGyroConfig, 0x08) ||
    !i2c_write_reg(addr, kMpuRegAccelConfig, 0x08))
  {
    return false;
  }
  return true;
}

bool ImuManager::read_mpu6050(float accel[3], float gyro[3])
{
  uint8_t raw[14]{};
  if (!i2c_read_reg(detected_addr_, kMpuRegAccelXoutH, raw, sizeof(raw))) {
    return false;
  }
  auto to_i16 = [&](std::size_t idx) -> int16_t {
      return static_cast<int16_t>((static_cast<uint16_t>(raw[idx]) << 8) | raw[idx + 1]);
    };

  accel[0] = static_cast<float>(to_i16(0)) * kMpuAccelScale4g;
  accel[1] = static_cast<float>(to_i16(2)) * kMpuAccelScale4g;
  accel[2] = static_cast<float>(to_i16(4)) * kMpuAccelScale4g;

  gyro[0] = static_cast<float>(to_i16(8)) * kMpuGyroScale500dps;
  gyro[1] = static_cast<float>(to_i16(10)) * kMpuGyroScale500dps;
  gyro[2] = static_cast<float>(to_i16(12)) * kMpuGyroScale500dps;
  return true;
}

void ImuManager::madgwick_update_imu(
  float gx, float gy, float gz, float ax, float ay, float az, float dt_s)
{
  float q0 = q0_;
  float q1 = q1_;
  float q2 = q2_;
  float q3 = q3_;

  float qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

  const float accel_norm_sq = ax * ax + ay * ay + az * az;
  if (accel_norm_sq > 1e-6f) {
    const float inv_norm = 1.0f / std::sqrt(accel_norm_sq);
    ax *= inv_norm;
    ay *= inv_norm;
    az *= inv_norm;

    const float _2q0 = 2.0f * q0;
    const float _2q1 = 2.0f * q1;
    const float _2q2 = 2.0f * q2;
    const float _2q3 = 2.0f * q3;
    const float _4q0 = 4.0f * q0;
    const float _4q1 = 4.0f * q1;
    const float _4q2 = 4.0f * q2;
    const float _8q1 = 8.0f * q1;
    const float _8q2 = 8.0f * q2;
    const float q0q0 = q0 * q0;
    const float q1q1 = q1 * q1;
    const float q2q2 = q2 * q2;
    const float q3q3 = q3 * q3;

    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 +
      _8q1 * q2q2 + _4q1 * az;
    float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 +
      _8q2 * q2q2 + _4q2 * az;
    float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

    const float s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (s_norm_sq > 1e-12f) {
      const float inv_s = 1.0f / std::sqrt(s_norm_sq);
      s0 *= inv_s;
      s1 *= inv_s;
      s2 *= inv_s;
      s3 *= inv_s;

      qDot1 -= kMadgwickBeta * s0;
      qDot2 -= kMadgwickBeta * s1;
      qDot3 -= kMadgwickBeta * s2;
      qDot4 -= kMadgwickBeta * s3;
    }
  }

  q0 += qDot1 * dt_s;
  q1 += qDot2 * dt_s;
  q2 += qDot3 * dt_s;
  q3 += qDot4 * dt_s;

  const float q_norm = std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  if (q_norm > 1e-12f) {
    const float inv_q = 1.0f / q_norm;
    q0_ = q0 * inv_q;
    q1_ = q1 * inv_q;
    q2_ = q2 * inv_q;
    q3_ = q3 * inv_q;
  }
}

bool ImuManager::configure(const PiToEspConfig & cfg)
{
  g_bno055.reset();
  g_icm20948.reset();
  detected_type_ = IMU_NONE;
  detected_addr_ = 0;

  q0_ = 1.0f;
  q1_ = 0.0f;
  q2_ = 0.0f;
  q3_ = 0.0f;

  for (std::size_t i = 0; i < 3; ++i) {
    gyro_bias_[i] = cfg.imu_gyro_bias[i];
    accel_bias_[i] = cfg.imu_accel_bias[i];
  }

  if (cfg.imu_type == IMU_NONE) {
    if (wire_started_) {
      Wire.end();
      wire_started_ = false;
    }
    return true;
  }

  if (wire_started_) {
    Wire.end();
    wire_started_ = false;
  }
  Wire.begin(cfg.i2c_sda_pin, cfg.i2c_scl_pin, kI2cFreqHz);
  Wire.setTimeOut(20);
  wire_started_ = true;

  auto try_bno055 = [&](uint8_t addr) -> bool {
      uint8_t id = 0;
      if (!i2c_read_reg(addr, kBnoRegChipId, &id, 1) || id != kBnoChipIdVal) {
        return false;
      }
      auto dev = std::make_unique<Adafruit_BNO055>(55, addr, &Wire);
      if (!dev->begin()) {
        return false;
      }
      dev->setExtCrystalUse(true);
      g_bno055 = std::move(dev);
      detected_type_ = IMU_BNO055;
      detected_addr_ = addr;
      return true;
    };

  auto try_icm20948 = [&](uint8_t addr) -> bool {
      uint8_t who = 0;
      (void)i2c_write_reg(addr, kIcmRegBankSel, 0x00);
      if (!i2c_read_reg(addr, kIcmRegWhoAmI, &who, 1) || who != kIcmWhoAmIVal) {
        return false;
      }
      auto dev = std::make_unique<ICM20948_WE>(&Wire, addr);
      if (!dev->init()) {
        return false;
      }
      dev->setAccRange(ICM20948_ACC_RANGE_4G);
      dev->setGyrRange(ICM20948_GYRO_RANGE_500);
      g_icm20948 = std::move(dev);
      detected_type_ = IMU_ICM20948;
      detected_addr_ = addr;
      return true;
    };

  auto try_mpu = [&](uint8_t addr) -> bool {
      if (!init_mpu6050(addr)) {
        return false;
      }
      detected_type_ = IMU_MPU6050;
      detected_addr_ = addr;
      return true;
    };

  const uint8_t forced_addr = cfg.imu_i2c_addr;
  if (cfg.imu_type == IMU_BNO055) {
    const uint8_t addrs[2] = {forced_addr ? forced_addr : uint8_t(0x28),
      forced_addr ? forced_addr : uint8_t(0x29)};
    return try_bno055(addrs[0]) || (forced_addr == 0 && try_bno055(addrs[1]));
  }
  if (cfg.imu_type == IMU_ICM20948) {
    const uint8_t addrs[2] = {forced_addr ? forced_addr : uint8_t(0x68),
      forced_addr ? forced_addr : uint8_t(0x69)};
    return try_icm20948(addrs[0]) || (forced_addr == 0 && try_icm20948(addrs[1]));
  }
  if (cfg.imu_type == IMU_MPU6050) {
    const uint8_t addrs[2] = {forced_addr ? forced_addr : uint8_t(0x68),
      forced_addr ? forced_addr : uint8_t(0x69)};
    return try_mpu(addrs[0]) || (forced_addr == 0 && try_mpu(addrs[1]));
  }

  // IMU_AUTO probing order: BNO055 -> ICM20948 -> MPU6050/6500/9250
  if (forced_addr != 0) {
    return try_bno055(forced_addr) || try_icm20948(forced_addr) || try_mpu(forced_addr);
  }
  return try_bno055(0x28) || try_bno055(0x29) ||
         try_icm20948(0x68) || try_icm20948(0x69) ||
         try_mpu(0x68) || try_mpu(0x69);
}

bool ImuManager::read(float dt_s, ImuSample & out)
{
  out.valid = false;
  if (detected_type_ == IMU_NONE) {
    return false;
  }

  float gyro[3]{0.0f, 0.0f, 0.0f};
  float accel[3]{0.0f, 0.0f, 0.0f};

  if (detected_type_ == IMU_BNO055 && g_bno055) {
    const imu::Quaternion q = g_bno055->getQuat();
    const imu::Vector<3> g = g_bno055->getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    const imu::Vector<3> a = g_bno055->getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);

    out.quat[0] = static_cast<float>(q.x());
    out.quat[1] = static_cast<float>(q.y());
    out.quat[2] = static_cast<float>(q.z());
    out.quat[3] = static_cast<float>(q.w());

    out.gyro[0] = static_cast<float>(g.x()) - gyro_bias_[0];
    out.gyro[1] = static_cast<float>(g.y()) - gyro_bias_[1];
    out.gyro[2] = static_cast<float>(g.z()) - gyro_bias_[2];

    out.accel[0] = static_cast<float>(a.x()) - accel_bias_[0];
    out.accel[1] = static_cast<float>(a.y()) - accel_bias_[1];
    out.accel[2] = static_cast<float>(a.z()) - accel_bias_[2];
    out.valid = true;
    return true;
  }

  if (detected_type_ == IMU_ICM20948 && g_icm20948) {
    g_icm20948->readSensor();
    xyzFloat g_raw{};
    xyzFloat a_raw{};
    g_icm20948->getGyrValues(&g_raw);
    g_icm20948->getGValues(&a_raw);
    gyro[0] = g_raw.x * kDegToRad;
    gyro[1] = g_raw.y * kDegToRad;
    gyro[2] = g_raw.z * kDegToRad;
    accel[0] = a_raw.x * kGravityMs2;
    accel[1] = a_raw.y * kGravityMs2;
    accel[2] = a_raw.z * kGravityMs2;
  } else if (detected_type_ == IMU_MPU6050) {
    if (!read_mpu6050(accel, gyro)) {
      return false;
    }
  } else {
    return false;
  }

  for (std::size_t i = 0; i < 3; ++i) {
    gyro[i] -= gyro_bias_[i];
    accel[i] -= accel_bias_[i];
  }

  if (dt_s > 0.0f && dt_s < 0.2f) {
    madgwick_update_imu(gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2], dt_s);
  }

  out.quat[0] = q1_;
  out.quat[1] = q2_;
  out.quat[2] = q3_;
  out.quat[3] = q0_;
  for (std::size_t i = 0; i < 3; ++i) {
    out.gyro[i] = gyro[i];
    out.accel[i] = accel[i];
  }
  out.valid = true;
  return true;
}

}  // namespace esp32_firmware
