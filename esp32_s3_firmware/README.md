# `esp32_s3_firmware`

PlatformIO / Arduino FreeRTOS firmware for the **ESP32-S3** (`esp32-s3-devkitc-1`), running closed-loop velocity PID control for 6 drive motors, 6 quadrature encoders, and I2C IMU telemetry over native USB-CDC.

> **Main Docs:** [Repository Home](../README.md) · [New-Device Setup](../docs/setup-new-device.md) · [Communication Protocol](../docs/communication-protocol.md) · [Parameters & Tuning](../docs/parameters-and-tuning.md)

---

## Architecture Overview

| Core | FreeRTOS Task | Rate / Priority | Responsibilities |
| :---: | :--- | :--- | :--- |
| **Core 0** | `comms_imu_task` | `100 Hz` telemetry / Priority `2` | USB-CDC COBS RX/TX (`921600` baud), config validation & ACK, I2C IMU sampling |
| **Core 1** | `control_task` | `100 Hz` (`vTaskDelayUntil`) / Priority `3` | Encoder sampling, low-pass velocity filter (`alpha = 0.35`), watchdog check, PID + feedforward PWM |

---

## Folder Structure

| File | Purpose |
| :--- | :--- |
| `platformio.ini` | Target `esp32-s3-devkitc-1` (`espressif32 @ 6.9.0`), native USB-CDC flags, and IMU libraries |
| `include/protocol.hpp` & `src/protocol.cpp` | Packed binary structs, COBS codec, CRC-16-CCITT, CRC-32 config hashing, and GPIO safety validator |
| `include/encoders.hpp` & `src/encoders.cpp` | Hybrid 6-channel 4× quadrature decoder (4× PCNT hardware units + 2× `IRAM_ATTR` GPIO ISRs) |
| `include/motor_pid.hpp` & `src/motor_pid.cpp` | 6-channel DIR+PWM (`20 kHz`, 10-bit LEDC) velocity PID + `kff` feedforward + `pwm_min_duty` kick |
| `include/imu_manager.hpp` & `src/imu_manager.cpp` | Auto-probing I2C driver for `BNO055`, `ICM20948`, and `MPU6050/6500/9250` (with Madgwick AHRS) |
| `src/main.cpp` | Dual-core task setup, USB-CDC framing loop, handshake handling, and shared state synchronization |

---

## Default Pin Mapping

Pins are **not hardcoded** in firmware—they are pushed at runtime from [`esp32_hardware_params.yaml`](../rocker_bogie_hardware/config/esp32_hardware_params.yaml). Below is the default mapping pushed on launch:

| Wheel (`Index`) | PWM Pin | DIR Pin | Enc A | Enc B | Encoder Backend |
| :--- | :---: | :---: | :---: | :---: | :--- |
| `FL` (`0`) | `4` | `17` | `1` | `2` | ESP32-S3 `PCNT` Unit `0` |
| `ML` (`1`) | `5` | `18` | `41` | `42` | ESP32-S3 `PCNT` Unit `1` |
| `RL` (`2`) | `6` | `8` | `39` | `40` | ESP32-S3 `PCNT` Unit `2` |
| `FR` (`3`) | `7` | `9` | `38` | `12` | ESP32-S3 `PCNT` Unit `3` |
| `MR` (`4`) | `15` | `10` | `13` | `14` | Dual-edge GPIO ISR |
| `RR` (`5`) | `16` | `11` | `21` | `47` | Dual-edge GPIO ISR |

- **Default I2C IMU Pins:** `SDA = 43`, `SCL = 44` (`400 kHz`)
- **Reserved / Forbidden Pins:** `19, 20` (USB-CDC), `22–37` (Flash/Octal PSRAM), `0, 3, 45, 46` (strapping)

---

## Build & Upload

```bash
cd esp32_s3_firmware
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
```

> Make sure the USB cable is plugged into the **native USB-CDC port** on the ESP32-S3 DevKitC-1 (`ARDUINO_USB_CDC_ON_BOOT=1`). You only need to re-flash when editing firmware C++ code—changing pins, signs, PID gains, or IMU settings only requires editing YAML.
