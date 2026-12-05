#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "rocker_bogie_hardware/hardware_config.hpp"
#include "rocker_bogie_hardware/protocol.hpp"

namespace rocker_bogie_hardware
{
namespace
{

TEST(ProtocolTest, CobsRoundTripWithEmbeddedZeros)
{
  const uint8_t raw[] = {0x00, 0x11, 0x00, 0x00, 0x22, 0x33, 0x00};
  uint8_t encoded[32]{};
  uint8_t decoded[32]{};

  const std::size_t enc_len = cobs_encode(raw, sizeof(raw), encoded);
  ASSERT_GT(enc_len, 0u);
  for (std::size_t i = 0; i < enc_len; ++i) {
    EXPECT_NE(encoded[i], 0x00);
  }

  const std::size_t dec_len = cobs_decode(encoded, enc_len, decoded);
  ASSERT_EQ(dec_len, sizeof(raw));
  EXPECT_EQ(std::memcmp(raw, decoded, sizeof(raw)), 0);
}

TEST(ProtocolTest, CobsRejectsMalformedFrames)
{
  uint8_t out[32]{};
  const uint8_t zero_code[] = {0x00, 0x01};
  EXPECT_EQ(cobs_decode(zero_code, sizeof(zero_code), out), 0u);

  const uint8_t truncated[] = {0x05, 0x11, 0x22};
  EXPECT_EQ(cobs_decode(truncated, sizeof(truncated), out), 0u);
}

TEST(ProtocolTest, PacketEncodeDecodeAndCrcValidation)
{
  PiToEspConfig cfg{};
  cfg.msg_id = MSG_CONFIG;
  cfg.protocol_version = PROTOCOL_VERSION;
  cfg.seq = 42;
  cfg.ticks_per_rev = 3007.2f;
  cfg.kp = 0.15f;
  cfg.cmd_timeout_ms = 250;

  uint8_t frame[MAX_COBS_FRAME_SIZE]{};
  std::size_t frame_len = 0;
  ASSERT_TRUE(encode_packet_frame(cfg, frame, sizeof(frame), frame_len));
  ASSERT_EQ(frame[frame_len - 1], 0x00);

  uint8_t decoded[MAX_RAW_PACKET_SIZE]{};
  const std::size_t dec_len = cobs_decode(frame, frame_len - 1, decoded);
  ASSERT_EQ(dec_len, sizeof(PiToEspConfig));
  EXPECT_TRUE(verify_packet_crc(decoded, dec_len));

  // Flip a byte and ensure CRC catches corruption
  decoded[10] ^= 0xFF;
  EXPECT_FALSE(verify_packet_crc(decoded, dec_len));
}

TEST(ProtocolTest, ConfigCrc32IgnoresSequenceNumber)
{
  PiToEspConfig cfg1{};
  cfg1.msg_id = MSG_CONFIG;
  cfg1.protocol_version = PROTOCOL_VERSION;
  cfg1.seq = 1;
  cfg1.ticks_per_rev = 1000.0f;

  PiToEspConfig cfg2 = cfg1;
  cfg2.seq = 99;
  EXPECT_EQ(compute_config_crc32(cfg1), compute_config_crc32(cfg2));

  cfg2.kp = 0.5f;
  EXPECT_NE(compute_config_crc32(cfg1), compute_config_crc32(cfg2));
}

TEST(HardwareConfigTest, LoadsValidYamlAndRejectsBadPins)
{
  const std::string tmp_path = "/tmp/test_esp32_hw_params.yaml";
  {
    std::ofstream out(tmp_path);
    out << "serial_port: /dev/ttyACM0\n"
        << "baud_rate: 921600\n"
        << "pwm_pins: [4, 5, 6, 7, 15, 16]\n"
        << "dir_pins: [17, 18, 8, 9, 10, 11]\n"
        << "enc_a_pins: [1, 41, 39, 38, 13, 21]\n"
        << "enc_b_pins: [2, 42, 40, 12, 14, 47]\n"
        << "i2c_sda_pin: 43\n"
        << "i2c_scl_pin: 44\n"
        << "ticks_per_rev: 3007.2\n"
        << "motor_dir_sign: [1, 1, 1, -1, -1, -1]\n"
        << "encoder_sign: [1, 1, 1, -1, -1, -1]\n"
        << "kp: 0.12\n"
        << "ki: 0.35\n"
        << "kd: 0.002\n"
        << "kff: 0.04\n"
        << "pwm_min_duty: 0.06\n"
        << "cmd_timeout_ms: 300\n"
        << "imu_type: bno055\n"
        << "imu_i2c_addr: 40\n";
  }

  HardwareConfig cfg;
  std::string err;
  ASSERT_TRUE(load_hardware_config_from_yaml(tmp_path, cfg, err)) << err;
  EXPECT_EQ(cfg.esp_cfg.imu_type, IMU_BNO055);
  EXPECT_EQ(cfg.esp_cfg.imu_i2c_addr, 40);
  EXPECT_EQ(cfg.esp_cfg.motor_dir_sign[3], -1);

  // Reserved USB pin 19 must be rejected
  cfg.esp_cfg.pwm_pins[0] = 19;
  EXPECT_FALSE(validate_esp32_s3_pin_config(cfg.esp_cfg, err));

  // Duplicate pin must be rejected
  cfg.esp_cfg.pwm_pins[0] = 4;
  cfg.esp_cfg.dir_pins[0] = 4;
  EXPECT_FALSE(validate_esp32_s3_pin_config(cfg.esp_cfg, err));

  std::remove(tmp_path.c_str());
}

TEST(HardwareConfigTest, LoadsShippedDefaultYaml)
{
#ifdef SOURCE_DIR
  const std::string yaml_path = std::string(SOURCE_DIR) + "/config/esp32_hardware_params.yaml";
  HardwareConfig cfg;
  std::string err;
  ASSERT_TRUE(load_hardware_config_from_yaml(yaml_path, cfg, err)) << err;
  EXPECT_EQ(cfg.serial_port, "/dev/ttyACM0");
  EXPECT_EQ(cfg.esp_cfg.imu_type, IMU_NONE);
  EXPECT_GT(cfg.esp_cfg.ticks_per_rev, 0.0f);
#else
  GTEST_SKIP() << "SOURCE_DIR not defined";
#endif
}

TEST(HardwareConfigTest, TicksToRadiansAndImuMountRotation)
{
  EXPECT_NEAR(ticks_to_radians(1000, 1000.0), 2.0 * M_PI, 1e-9);
  EXPECT_NEAR(ticks_to_radians(-500, 1000.0), -M_PI, 1e-9);

  // PCB rotated +90 deg yaw relative to imu_link: PCB +X aligns with imu_link +Y
  const std::array<double, 3> rpy = {0.0, 0.0, M_PI / 2.0};
  const float q_pcb[4] = {0.0f, 0.0f, std::sin(static_cast<float>(M_PI / 4.0)),
    std::cos(static_cast<float>(M_PI / 4.0))};
  const float gyro_pcb[3] = {1.0f, 0.0f, 0.0f};
  const float accel_pcb[3] = {0.0f, 0.0f, 9.81f};

  double q_link[4]{};
  double gyro_link[3]{};
  double accel_link[3]{};
  apply_imu_mount_rotation(rpy, q_pcb, gyro_pcb, accel_pcb, q_link, gyro_link, accel_link);

  EXPECT_NEAR(q_link[0], 0.0, 1e-6);
  EXPECT_NEAR(q_link[1], 0.0, 1e-6);
  EXPECT_NEAR(q_link[2], 0.0, 1e-6);
  EXPECT_NEAR(q_link[3], 1.0, 1e-6);
  EXPECT_NEAR(gyro_link[0], 0.0, 1e-6);
  EXPECT_NEAR(gyro_link[1], 1.0, 1e-6);
  EXPECT_NEAR(gyro_link[2], 0.0, 1e-6);
  EXPECT_NEAR(accel_link[2], 9.81, 1e-5);
}

}  // namespace
}  // namespace rocker_bogie_hardware
