#include <Arduino.h>

#include <cmath>
#include <cstring>

#include "encoders.hpp"
#include "imu_manager.hpp"
#include "motor_pid.hpp"
#include "protocol.hpp"

using namespace esp32_firmware;

namespace
{

constexpr uint32_t kControlPeriodMs = 10;  // 100 Hz control & telemetry loop
constexpr float kTwoPi = 6.283185307f;
constexpr float kVelFilterAlpha = 0.35f;

EncoderBank g_encoders;
MotorPidBank g_motors;
ImuManager g_imu;

portMUX_TYPE g_shared_mux = portMUX_INITIALIZER_UNLOCKED;

struct SharedState
{
  bool configured = false;
  bool pending_reconfig = false;
  uint32_t active_config_crc32 = 0;
  PiToEspConfig active_cfg{};
  PiToEspConfig next_cfg{};

  bool motors_enabled = false;
  bool watchdog_tripped = false;
  uint16_t last_cmd_seq = 0;
  uint32_t last_cmd_ms = 0;
  float target_vel_rad_s[NUM_WHEELS]{};

  int32_t encoder_ticks[NUM_WHEELS]{};
  float wheel_vel_rad_s[NUM_WHEELS]{};
  ImuSample imu{};
} g_shared;

void send_frame_usb(const uint8_t * frame, std::size_t len)
{
  if (Serial) {
    Serial.write(frame, len);
  }
}

void send_config_ack(
  uint8_t status, uint16_t seq_ack, uint32_t cfg_crc32, uint8_t imu_type, uint8_t imu_addr)
{
  EspToPiConfigAck ack{};
  ack.msg_id = MSG_CONFIG_ACK;
  ack.status = status;
  ack.seq_ack = seq_ack;
  ack.config_crc32 = cfg_crc32;
  ack.detected_imu_type = imu_type;
  ack.detected_imu_addr = imu_addr;

  uint8_t frame[MAX_COBS_FRAME_SIZE]{};
  std::size_t frame_len = 0;
  if (encode_packet_frame(ack, frame, sizeof(frame), frame_len)) {
    send_frame_usb(frame, frame_len);
  }
}

void handle_decoded_packet(const uint8_t * payload, std::size_t len)
{
  if (len == sizeof(PiToEspCommand) && payload[0] == MSG_COMMAND) {
    PiToEspCommand cmd{};
    std::memcpy(&cmd, payload, sizeof(cmd));

    portENTER_CRITICAL(&g_shared_mux);
    g_shared.last_cmd_seq = cmd.seq;
    g_shared.last_cmd_ms = millis();
    g_shared.motors_enabled = (cmd.flags & CMD_FLAG_ENABLE_MOTORS) != 0;
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      g_shared.target_vel_rad_s[i] = cmd.target_vel_rad_s[i];
    }
    portEXIT_CRITICAL(&g_shared_mux);
    return;
  }

  if (len == sizeof(PiToEspConfig) && payload[0] == MSG_CONFIG) {
    PiToEspConfig cfg{};
    std::memcpy(&cfg, payload, sizeof(cfg));

    uint8_t status = validate_config(cfg);
    const uint32_t cfg_crc32 = compute_config_crc32(cfg);

    if (status == ACK_OK) {
      // Configure I2C IMU on Core 0 right away; hand off GPIO reconfig to Core 1 cleanly.
      const bool imu_ok = g_imu.configure(cfg);
      if (!imu_ok && cfg.imu_type != IMU_NONE) {
        status |= ACK_ERR_IMU_INIT;
      }
      if (status == ACK_OK) {
        portENTER_CRITICAL(&g_shared_mux);
        g_shared.next_cfg = cfg;
        g_shared.active_config_crc32 = cfg_crc32;
        g_shared.pending_reconfig = true;
        g_shared.configured = false;
        g_shared.motors_enabled = false;
        portEXIT_CRITICAL(&g_shared_mux);

        // Wait up to 50 ms for Core 1 to finish applying motor/encoder GPIO config before ACKing.
        const uint32_t wait_start = millis();
        while (millis() - wait_start < 50) {
          bool done = false;
          portENTER_CRITICAL(&g_shared_mux);
          done = !g_shared.pending_reconfig;
          portEXIT_CRITICAL(&g_shared_mux);
          if (done) {
            break;
          }
          vTaskDelay(pdMS_TO_TICKS(1));
        }
      }
    }

    send_config_ack(
      status, cfg.seq, cfg_crc32, g_imu.detected_type(), g_imu.detected_addr());
  }
}

void control_task(void *)
{
  TickType_t last_wake = xTaskGetTickCount();
  uint32_t last_us = micros();
  int32_t prev_ticks[NUM_WHEELS]{};
  float filtered_vel[NUM_WHEELS]{};

  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kControlPeriodMs));

    const uint32_t now_us = micros();
    const float dt_s = static_cast<float>(now_us - last_us) * 1e-6f;
    last_us = now_us;

    bool do_reconfig = false;
    PiToEspConfig new_cfg{};
    portENTER_CRITICAL(&g_shared_mux);
    if (g_shared.pending_reconfig) {
      do_reconfig = true;
      new_cfg = g_shared.next_cfg;
      g_shared.pending_reconfig = false;
    }
    portEXIT_CRITICAL(&g_shared_mux);

    if (do_reconfig) {
      g_motors.configure(new_cfg);
      g_encoders.configure(new_cfg.enc_a_pins, new_cfg.enc_b_pins, new_cfg.encoder_sign);
      for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
        prev_ticks[i] = 0;
        filtered_vel[i] = 0.0f;
      }
      portENTER_CRITICAL(&g_shared_mux);
      g_shared.active_cfg = new_cfg;
      g_shared.configured = true;
      g_shared.last_cmd_ms = millis();
      portEXIT_CRITICAL(&g_shared_mux);
    }

    bool configured = false;
    bool motors_enabled = false;
    uint32_t last_cmd_ms = 0;
    uint16_t timeout_ms = 300;
    float ticks_per_rev = 1.0f;
    float target_vel[NUM_WHEELS]{};

    portENTER_CRITICAL(&g_shared_mux);
    configured = g_shared.configured;
    motors_enabled = g_shared.motors_enabled;
    last_cmd_ms = g_shared.last_cmd_ms;
    timeout_ms = g_shared.active_cfg.cmd_timeout_ms;
    ticks_per_rev = g_shared.active_cfg.ticks_per_rev;
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      target_vel[i] = g_shared.target_vel_rad_s[i];
    }
    portEXIT_CRITICAL(&g_shared_mux);

    if (!configured) {
      g_motors.stop_all();
      continue;
    }

    const uint32_t now_ms = millis();
    const bool watchdog_tripped = (now_ms - last_cmd_ms) > timeout_ms;
    const bool allow_drive = motors_enabled && !watchdog_tripped;

    int32_t curr_ticks[NUM_WHEELS]{};
    g_encoders.sample_all(curr_ticks);

    const float rad_per_tick = (ticks_per_rev > 0.0f) ? (kTwoPi / ticks_per_rev) : 0.0f;
    if (dt_s > 0.0f && dt_s < 0.2f) {
      for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
        const int32_t delta = curr_ticks[i] - prev_ticks[i];
        prev_ticks[i] = curr_ticks[i];
        const float raw_vel = (static_cast<float>(delta) * rad_per_tick) / dt_s;
        filtered_vel[i] =
          kVelFilterAlpha * raw_vel + (1.0f - kVelFilterAlpha) * filtered_vel[i];
      }
    }

    g_motors.update(dt_s, target_vel, filtered_vel, allow_drive);

    portENTER_CRITICAL(&g_shared_mux);
    g_shared.watchdog_tripped = watchdog_tripped;
    for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
      g_shared.encoder_ticks[i] = curr_ticks[i];
      g_shared.wheel_vel_rad_s[i] = filtered_vel[i];
    }
    portEXIT_CRITICAL(&g_shared_mux);
  }
}

void comms_imu_task(void *)
{
  uint8_t rx_buf[MAX_COBS_FRAME_SIZE]{};
  std::size_t rx_len = 0;
  uint32_t last_telem_ms = millis();
  uint32_t last_imu_us = micros();

  for (;;) {
    while (Serial.available() > 0) {
      const int ch = Serial.read();
      if (ch < 0) {
        break;
      }
      const uint8_t byte = static_cast<uint8_t>(ch);
      if (byte == 0x00) {
        if (rx_len > 0) {
          uint8_t decoded[MAX_RAW_PACKET_SIZE]{};
          const std::size_t dec_len = cobs_decode(rx_buf, rx_len, decoded);
          if (dec_len >= 3 && verify_packet_crc(decoded, dec_len)) {
            handle_decoded_packet(decoded, dec_len);
          }
          rx_len = 0;
        }
      } else if (rx_len < MAX_COBS_FRAME_SIZE) {
        rx_buf[rx_len++] = byte;
      } else {
        rx_len = 0;
      }
    }

    const uint32_t now_ms = millis();
    if (now_ms - last_telem_ms >= kControlPeriodMs) {
      last_telem_ms = now_ms;

      const uint32_t now_us = micros();
      const float imu_dt = static_cast<float>(now_us - last_imu_us) * 1e-6f;
      last_imu_us = now_us;

      ImuSample sample{};
      if (g_imu.detected_type() != IMU_NONE) {
        (void)g_imu.read(imu_dt, sample);
      }

      EspToPiTelemetry telem{};
      telem.msg_id = MSG_TELEMETRY;
      telem.esp_timestamp_ms = now_ms;

      portENTER_CRITICAL(&g_shared_mux);
      const bool skip_telem = g_shared.pending_reconfig;
      telem.status_flags = 0;
      if (g_shared.configured) {
        telem.status_flags |= TELEM_FLAG_CONFIGURED;
      }
      if (g_shared.motors_enabled && !g_shared.watchdog_tripped) {
        telem.status_flags |= TELEM_FLAG_MOTORS_ENABLED;
      }
      if (g_shared.watchdog_tripped) {
        telem.status_flags |= TELEM_FLAG_WATCHDOG_TRIPPED;
      }
      if (sample.valid) {
        telem.status_flags |= TELEM_FLAG_IMU_OK;
      }
      telem.seq_ack = g_shared.last_cmd_seq;
      telem.active_config_crc32 = g_shared.configured ? g_shared.active_config_crc32 : 0u;
      for (std::size_t i = 0; i < NUM_WHEELS; ++i) {
        telem.encoder_ticks[i] = g_shared.encoder_ticks[i];
        telem.wheel_vel_rad_s[i] = g_shared.wheel_vel_rad_s[i];
      }
      portEXIT_CRITICAL(&g_shared_mux);

      if (skip_telem) {
        vTaskDelay(pdMS_TO_TICKS(1));
        continue;
      }

      for (std::size_t i = 0; i < 4; ++i) {
        telem.imu_quat[i] = sample.quat[i];
      }
      for (std::size_t i = 0; i < 3; ++i) {
        telem.imu_gyro[i] = sample.gyro[i];
        telem.imu_accel[i] = sample.accel[i];
      }

      uint8_t frame[MAX_COBS_FRAME_SIZE]{};
      std::size_t frame_len = 0;
      if (encode_packet_frame(telem, frame, sizeof(frame), frame_len)) {
        send_frame_usb(frame, frame_len);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

}  // namespace

void setup()
{
  Serial.begin(921600);
  Serial.setRxBufferSize(1024);

  xTaskCreatePinnedToCore(control_task, "control_task", 8192, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(comms_imu_task, "comms_imu_task", 8192, nullptr, 2, nullptr, 0);
}

void loop()
{
  vTaskDelay(pdMS_TO_TICKS(1000));
}
