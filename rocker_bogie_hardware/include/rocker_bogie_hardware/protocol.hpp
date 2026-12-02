#pragma once

#include <cstddef>
#include <cstdint>

namespace rocker_bogie_hardware
{

constexpr std::size_t NUM_WHEELS = 6;
constexpr uint8_t PROTOCOL_VERSION = 1;

constexpr uint8_t MSG_COMMAND = 0x01;     // Pi -> ESP32 (control loop)
constexpr uint8_t MSG_TELEMETRY = 0x02;   // ESP32 -> Pi (control loop)
constexpr uint8_t MSG_CONFIG = 0x03;      // Pi -> ESP32 (initialization)
constexpr uint8_t MSG_CONFIG_ACK = 0x04;  // ESP32 -> Pi (initialization ack)

enum ImuType : uint8_t
{
  IMU_AUTO = 0,
  IMU_MPU6050 = 1,
  IMU_BNO055 = 2,
  IMU_ICM20948 = 3,
  IMU_NONE = 255
};

// PiToEspCommand::flags bits
constexpr uint8_t CMD_FLAG_ENABLE_MOTORS = (1u << 0);

// EspToPiTelemetry::status_flags bits
constexpr uint8_t TELEM_FLAG_CONFIGURED = (1u << 0);
constexpr uint8_t TELEM_FLAG_MOTORS_ENABLED = (1u << 1);
constexpr uint8_t TELEM_FLAG_WATCHDOG_TRIPPED = (1u << 2);
constexpr uint8_t TELEM_FLAG_IMU_OK = (1u << 3);

// EspToPiConfigAck::status bits (0 == OK)
constexpr uint8_t ACK_OK = 0;
constexpr uint8_t ACK_ERR_VERSION = (1u << 0);
constexpr uint8_t ACK_ERR_BAD_PIN = (1u << 1);
constexpr uint8_t ACK_ERR_DUP_PIN = (1u << 2);
constexpr uint8_t ACK_ERR_IMU_INIT = (1u << 3);
constexpr uint8_t ACK_ERR_BAD_PARAM = (1u << 4);

#pragma pack(push, 1)

struct PiToEspConfig
{
  uint8_t msg_id;             // MSG_CONFIG (0x03)
  uint8_t protocol_version;   // PROTOCOL_VERSION (1)
  uint16_t seq;
  // ESP32-S3 GPIO pin assignments — order: [FL, ML, RL, FR, MR, RR]
  int8_t pwm_pins[NUM_WHEELS];
  int8_t dir_pins[NUM_WHEELS];
  int8_t enc_a_pins[NUM_WHEELS];
  int8_t enc_b_pins[NUM_WHEELS];
  int8_t i2c_sda_pin;
  int8_t i2c_scl_pin;
  // Mechanical & wiring calibration
  float ticks_per_rev;                  // 4x A/B quadrature ticks per wheel output rev
  int8_t motor_dir_sign[NUM_WHEELS];    // +1 or -1 per wheel
  int8_t encoder_sign[NUM_WHEELS];      // +1 or -1 per wheel
  // Velocity PID + feedforward (shared across all 6 drive motors)
  float kp;
  float ki;
  float kd;
  float kff;
  float pwm_min_duty;         // static-friction deadband compensation [0..1]
  uint16_t cmd_timeout_ms;    // motor watchdog timeout [ms]
  // I2C IMU settings & calibration offsets
  uint8_t imu_type;           // ImuType enum
  uint8_t imu_i2c_addr;       // 0 = auto/default address
  float imu_gyro_bias[3];     // [rad/s]
  float imu_accel_bias[3];    // [m/s^2]
  uint16_t crc16;
};

struct EspToPiConfigAck
{
  uint8_t msg_id;             // MSG_CONFIG_ACK (0x04)
  uint8_t status;             // ACK_OK (0) or ACK_ERR_* bitmask
  uint16_t seq_ack;
  uint32_t config_crc32;      // hash of active config body
  uint8_t detected_imu_type;  // ImuType enum
  uint8_t detected_imu_addr;  // 7-bit I2C address (0 if none)
  uint16_t crc16;
};

struct PiToEspCommand
{
  uint8_t msg_id;             // MSG_COMMAND (0x01)
  uint8_t flags;              // CMD_FLAG_*
  uint16_t seq;
  float target_vel_rad_s[NUM_WHEELS];
  uint16_t crc16;
};

struct EspToPiTelemetry
{
  uint8_t msg_id;             // MSG_TELEMETRY (0x02)
  uint8_t status_flags;       // TELEM_FLAG_*
  uint16_t seq_ack;
  uint32_t esp_timestamp_ms;
  uint32_t active_config_crc32;
  int32_t encoder_ticks[NUM_WHEELS];
  float wheel_vel_rad_s[NUM_WHEELS];
  float imu_quat[4];          // x, y, z, w
  float imu_gyro[3];          // rad/s
  float imu_accel[3];         // m/s^2
  uint16_t crc16;
};

#pragma pack(pop)

constexpr std::size_t MAX_RAW_PACKET_SIZE = 128;
constexpr std::size_t MAX_COBS_FRAME_SIZE = 136;  // raw + COBS overhead + trailing 0x00

static_assert(sizeof(PiToEspConfig) <= MAX_RAW_PACKET_SIZE, "PiToEspConfig exceeds buffer");
static_assert(sizeof(EspToPiConfigAck) <= MAX_RAW_PACKET_SIZE, "EspToPiConfigAck exceeds buffer");
static_assert(sizeof(PiToEspCommand) <= MAX_RAW_PACKET_SIZE, "PiToEspCommand exceeds buffer");
static_assert(sizeof(EspToPiTelemetry) <= MAX_RAW_PACKET_SIZE, "EspToPiTelemetry exceeds buffer");

uint16_t crc16_ccitt(const uint8_t * data, std::size_t length);
uint32_t crc32_bytes(const uint8_t * data, std::size_t length);
uint32_t compute_config_crc32(const PiToEspConfig & cfg);

/// Encodes `length` bytes using COBS (does NOT append trailing 0x00 delimiter).
std::size_t cobs_encode(const uint8_t * input, std::size_t length, uint8_t * output);

/// Decodes a COBS block (without trailing 0x00). Returns decoded size, or 0 if malformed.
std::size_t cobs_decode(const uint8_t * input, std::size_t length, uint8_t * output);

bool verify_packet_crc(const uint8_t * payload, std::size_t length);

template<typename PacketT>
bool encode_packet_frame(
  PacketT & pkt, uint8_t * frame_out, std::size_t frame_cap, std::size_t & frame_len_out)
{
  const std::size_t raw_len = sizeof(PacketT);
  if (raw_len < 3 || frame_cap < raw_len + 3) {
    return false;
  }
  pkt.crc16 = crc16_ccitt(reinterpret_cast<const uint8_t *>(&pkt), raw_len - sizeof(uint16_t));
  const std::size_t encoded_len =
    cobs_encode(reinterpret_cast<const uint8_t *>(&pkt), raw_len, frame_out);
  if (encoded_len == 0 || encoded_len + 1 > frame_cap) {
    return false;
  }
  frame_out[encoded_len] = 0x00;
  frame_len_out = encoded_len + 1;
  return true;
}

}  // namespace rocker_bogie_hardware
