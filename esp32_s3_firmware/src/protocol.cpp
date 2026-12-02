#include "protocol.hpp"

#include <cmath>
#include <cstring>

namespace esp32_firmware
{

namespace
{

bool is_safe_esp32_s3_gpio(int8_t gpio)
{
  if (gpio < 0 || gpio > 48) {
    return false;
  }
  if (gpio == 19 || gpio == 20) {
    return false;  // USB-CDC D-/D+
  }
  if (gpio >= 22 && gpio <= 37) {
    return false;  // Non-existent / SPI Flash / Octal PSRAM
  }
  if (gpio == 0 || gpio == 3 || gpio == 45 || gpio == 46) {
    return false;  // Boot strapping pins
  }
  return true;
}

}  // namespace

uint16_t crc16_ccitt(const uint8_t * data, std::size_t length)
{
  uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000u) != 0u) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

uint32_t crc32_bytes(const uint8_t * data, std::size_t length)
{
  uint32_t crc = 0xFFFFFFFFu;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      const uint32_t mask = -(crc & 1u);
      crc = (crc >> 1) ^ (0xEDB88320u & mask);
    }
  }
  return ~crc;
}

uint32_t compute_config_crc32(const PiToEspConfig & cfg)
{
  constexpr std::size_t header_skip = offsetof(PiToEspConfig, pwm_pins);
  constexpr std::size_t body_len = sizeof(PiToEspConfig) - header_skip - sizeof(uint16_t);
  const uint8_t * raw = reinterpret_cast<const uint8_t *>(&cfg);
  return crc32_bytes(raw + header_skip, body_len);
}

std::size_t cobs_encode(const uint8_t * input, std::size_t length, uint8_t * output)
{
  if (input == nullptr || output == nullptr || length == 0) {
    return 0;
  }

  std::size_t read_index = 0;
  std::size_t write_index = 1;
  std::size_t code_index = 0;
  uint8_t code = 1;

  while (read_index < length) {
    if (input[read_index] == 0) {
      output[code_index] = code;
      code = 1;
      code_index = write_index++;
      read_index++;
    } else {
      output[write_index++] = input[read_index++];
      code++;
      if (code == 0xFF) {
        output[code_index] = code;
        code = 1;
        code_index = write_index++;
      }
    }
  }

  output[code_index] = code;
  return write_index;
}

std::size_t cobs_decode(const uint8_t * input, std::size_t length, uint8_t * output)
{
  if (input == nullptr || output == nullptr || length == 0) {
    return 0;
  }

  std::size_t read_index = 0;
  std::size_t write_index = 0;

  while (read_index < length) {
    const uint8_t code = input[read_index++];
    if (code == 0) {
      return 0;
    }
    const std::size_t copy_count = static_cast<std::size_t>(code) - 1;
    if (read_index + copy_count > length) {
      return 0;
    }
    for (std::size_t i = 0; i < copy_count; ++i) {
      const uint8_t byte = input[read_index++];
      if (byte == 0) {
        return 0;
      }
      output[write_index++] = byte;
    }
    if (code < 0xFF && read_index < length) {
      output[write_index++] = 0;
    }
  }

  return write_index;
}

bool verify_packet_crc(const uint8_t * payload, std::size_t length)
{
  if (payload == nullptr || length < 3) {
    return false;
  }
  uint16_t received_crc = 0;
  std::memcpy(&received_crc, payload + length - sizeof(uint16_t), sizeof(uint16_t));
  const uint16_t computed_crc = crc16_ccitt(payload, length - sizeof(uint16_t));
  return received_crc == computed_crc;
}

uint8_t validate_config(const PiToEspConfig & cfg)
{
  uint8_t status = ACK_OK;
  if (cfg.protocol_version != PROTOCOL_VERSION) {
    status |= ACK_ERR_VERSION;
  }

  if (!std::isfinite(cfg.ticks_per_rev) || cfg.ticks_per_rev <= 0.0f ||
    !std::isfinite(cfg.kp) || cfg.kp < 0.0f ||
    !std::isfinite(cfg.ki) || cfg.ki < 0.0f ||
    !std::isfinite(cfg.kd) || cfg.kd < 0.0f ||
    !std::isfinite(cfg.kff) || cfg.kff < 0.0f ||
    !std::isfinite(cfg.pwm_min_duty) || cfg.pwm_min_duty < 0.0f || cfg.pwm_min_duty > 0.5f ||
    cfg.cmd_timeout_ms == 0)
  {
    status |= ACK_ERR_BAD_PARAM;
  }

  uint64_t used_mask = 0;
  auto check_pin = [&](int8_t pin) {
      if (!is_safe_esp32_s3_gpio(pin)) {
        status |= ACK_ERR_BAD_PIN;
        return;
      }
      const uint64_t bit = 1ULL << static_cast<uint8_t>(pin);
      if ((used_mask & bit) != 0ULL) {
        status |= ACK_ERR_DUP_PIN;
      }
      used_mask |= bit;
    };

  for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
    check_pin(cfg.pwm_pins[i]);
    check_pin(cfg.dir_pins[i]);
    check_pin(cfg.enc_a_pins[i]);
    check_pin(cfg.enc_b_pins[i]);
    if ((cfg.motor_dir_sign[i] != 1 && cfg.motor_dir_sign[i] != -1) ||
      (cfg.encoder_sign[i] != 1 && cfg.encoder_sign[i] != -1))
    {
      status |= ACK_ERR_BAD_PARAM;
    }
  }

  if (cfg.imu_type != IMU_NONE) {
    check_pin(cfg.i2c_sda_pin);
    check_pin(cfg.i2c_scl_pin);
  }

  return status;
}

}  // namespace esp32_firmware
