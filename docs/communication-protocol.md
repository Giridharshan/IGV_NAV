# Communication & Protocol Architecture

This document explains how velocity commands travel from `/cmd_vel` to the ESP32-S3 motors, how encoder and IMU data flow back into ROS 2, and how the binary USB-CDC protocol keeps the link safe and synchronized.

---

## Table of Contents

- [1. End-to-End Data Flow](#1-end-to-end-data-flow)
- [2. ROS 2 Node & Topic Pipeline](#2-ros-2-node--topic-pipeline)
- [3. USB-CDC Framing & Integrity](#3-usb-cdc-framing--integrity)
- [4. Startup Handshake & Runtime Auto-Recovery](#4-startup-handshake--runtime-auto-recovery)
- [5. Binary Packet Reference](#5-binary-packet-reference)
- [6. ESP32-S3 Dual-Core Execution Model](#6-esp32-s3-dual-core-execution-model)
- [7. Watchdogs & Safety Layers](#7-watchdogs--safety-layers)

---

## 1. End-to-End Data Flow

```mermaid
flowchart TB
    Cmd["/cmd_vel\n(Twist / TwistStamped)"] --> Ctrl["rocker_bogie_controller\n50 Hz IK + Steering Guard + Odometry"]
    Ctrl -->|"/wheel_controller/commands\nFloat64MultiArray[6]"| WC["wheel_controller\n(JointGroupVelocityController)"]
    Ctrl -.->|"/steering_controller/commands\nFloat64MultiArray[4]"| Future["Future 4-Steer Hardware"]

    WC -->|"velocity cmd [rad/s]"| HW["Esp32DriveImuHardware\n(ros2_control @ 100 Hz)"]
    HW -->|"COBS + CRC-16\nMSG_CONFIG / MSG_COMMAND"| USB["USB-CDC (/dev/ttyACM0 @ 921600)"]
    USB <--> ESP["ESP32-S3 Firmware\nCore 0 (USB + IMU) · Core 1 (PID + Encoders)"]
    USB -->|"COBS + CRC-16\nMSG_CONFIG_ACK / MSG_TELEMETRY"| HW

    HW -->|"joint pos & vel"| JSB["joint_state_broadcaster\n-> /joint_states"]
    HW -->|"quat, gyro, accel"| IMUB["imu_broadcaster\n-> IMUSensorBroadcaster"]
    JSB -->|"/joint_states"| Ctrl
    Ctrl -->|"/odom + odom->base_footprint TF"| Nav["Navigation / Visualization"]
```

---

## 2. ROS 2 Node & Topic Pipeline

| Stage | Node / Controller | Input | Output | Rate |
| :--- | :--- | :--- | :--- | :--- |
| **Kinematics & Odom** | `rocker_bogie_controller` | `/cmd_vel`, `/joint_states` | `/wheel_controller/commands`, `/steering_controller/commands`, `/odom`, TF | `50 Hz` |
| **Controller Manager** | `ros2_control_node` | `/wheel_controller/commands` | `Esp32DriveImuHardware::write()` & `read()` | `100 Hz` |
| **Joint Broadcaster** | `joint_state_broadcaster` | 6 wheel `position` & `velocity` interfaces | `/joint_states` | `100 Hz` |
| **IMU Broadcaster** | `imu_broadcaster` | `imu_sensor` (10 state interfaces) | IMU message (`sensor_msgs/msg/Imu`) | `100 Hz` |

<br>

### Wheel & Steering Ordering Conventions

Every 6-wheel array across YAML, C++, Python, and firmware uses the exact same index order:

| Index | Wheel Joint Name | Code Label | Steering Joint (Controller Output) |
| :---: | :--- | :---: | :--- |
| `0` | `front_wheel_joint_left` | `FL` | `front_wheel_joint_L` |
| `1` | `middle_wheel_joint_left` | `ML` | *(fixed)* |
| `2` | `rear_wheel_joint_left` | `RL` | `rear_wheel_joint_L` |
| `3` | `front_wheel_joint_right` | `FR` | `front_wheel_joint_R` |
| `4` | `middle_wheel_joint_right` | `MR` | *(fixed)* |
| `5` | `rear_wheel_joint_right` | `RR` | `rear_wheel_joint_R` |

---

## 3. USB-CDC Framing & Integrity

Communication between `rocker_bogie_hardware` and `esp32_s3_firmware` uses raw binary packets over native USB-CDC (`/dev/ttyACM0`, `921600` baud in `termios` raw `8N1` mode):

- **DTR / RTS Handling:** On `SerialPort::open()`, the host asserts `DTR` (so ESP32-S3 TinyUSB CDC `if (Serial)` becomes ready) and clears `RTS` (preventing unwanted auto-reset into bootloader mode).
- **COBS Framing:** Each packed C++ struct (`<= 128` bytes raw) is encoded with **Consistent Overhead Byte Stuffing (COBS)** into a `<= 136`-byte frame terminated by a single `0x00` delimiter byte. Because COBS eliminates `0x00` bytes inside the payload, the receiver always recovers packet boundaries cleanly even after dropped bytes or mid-stream connections.
- **CRC-16-CCITT:** Every packet carries a trailing 2-byte `crc16` (`poly = 0x1021`, `init = 0xFFFF`). Frames failing COBS decoding or CRC-16 verification are silently discarded.

---

## 4. Startup Handshake & Runtime Auto-Recovery

```mermaid
sequenceDiagram
    participant Host as ROS 2 (Esp32DriveImuHardware)
    participant Core0 as ESP32-S3 Core 0 (Comms + IMU)
    participant Core1 as ESP32-S3 Core 1 (PID + Encoders)

    Note over Host,Core1: 1. Lifecycle on_configure()
    Host->>Core0: MSG_CONFIG (0x03) — GPIOs, signs, PID, ticks_per_rev, IMU
    Core0->>Core0: validate_config() + I2C IMU init
    Core0->>Core1: Hand off next_cfg (wait up to 50 ms)
    Core1->>Core1: Configure LEDC PWM + PCNT/ISR encoders
    Core0-->>Host: MSG_CONFIG_ACK (0x04) — ACK_OK + config_crc32 + IMU info

    Note over Host,Core1: 2. Lifecycle on_activate() + 100 Hz Loop
    loop Every 10 ms
        Host->>Core0: MSG_COMMAND (0x01) — CMD_FLAG_ENABLE_MOTORS + 6 rad/s targets
        Core0-->>Host: MSG_TELEMETRY (0x02) — flags, active_config_crc32, ticks, vel, IMU
    end

    Note over Host,Core1: 3. Brownout / MCU Reset Auto-Recovery
    Core0-->>Host: MSG_TELEMETRY (CONFIGURED=0 or CRC32 mismatch)
    Host->>Core0: Automatically re-sends MSG_CONFIG (0x03)
```

<br>

During `on_configure()`, the host attempts up to **4** config handshakes within `handshake_timeout_ms` (default `2000` ms). Both sides compute a **CRC-32** hash over the configuration body (`compute_config_crc32()`), ensuring the ESP32-S3 is running the exact calibration from your YAML file.

If the ESP32-S3 resets mid-run (e.g., power brownout), the next telemetry frame either clears `TELEM_FLAG_CONFIGURED` or reports `active_config_crc32 != expected_config_crc32_`, and the host automatically re-pushes `MSG_CONFIG` (with a 25-cycle cooldown).

---

## 5. Binary Packet Reference

All packets are `#pragma pack(push, 1)` little-endian structs defined identically in `rocker_bogie_hardware/include/rocker_bogie_hardware/protocol.hpp` and `esp32_s3_firmware/include/protocol.hpp`.

| Message | ID | Direction | Contents |
| :--- | :---: | :--- | :--- |
| **`PiToEspCommand`** | `0x01` | Host → ESP32 | `flags` (`CMD_FLAG_ENABLE_MOTORS`), `seq`, `target_vel_rad_s[6]`, `crc16` |
| **`EspToPiTelemetry`** | `0x02` | ESP32 → Host | `status_flags`, `seq_ack`, `esp_timestamp_ms`, `active_config_crc32`, `encoder_ticks[6]`, `wheel_vel_rad_s[6]`, `imu_quat[4]`, `imu_gyro[3]`, `imu_accel[3]`, `crc16` |
| **`PiToEspConfig`** | `0x03` | Host → ESP32 | `protocol_version` (`1`), `seq`, 26 GPIO pin numbers, `ticks_per_rev`, signs, PID+kff gains, `pwm_min_duty`, `cmd_timeout_ms`, IMU type/addr/biases, `crc16` |
| **`EspToPiConfigAck`** | `0x04` | ESP32 → Host | `status` (`ACK_OK` or error mask), `seq_ack`, `config_crc32`, `detected_imu_type`, `detected_imu_addr`, `crc16` |

<br>

### Status & Error Bitmasks

- **`EspToPiTelemetry::status_flags`:**
  - `0x01` (`TELEM_FLAG_CONFIGURED`) — Valid config active on MCU
  - `0x02` (`TELEM_FLAG_MOTORS_ENABLED`) — Drive enabled and watchdog clear
  - `0x04` (`TELEM_FLAG_WATCHDOG_TRIPPED`) — No valid `MSG_COMMAND` received within `cmd_timeout_ms`
  - `0x08` (`TELEM_FLAG_IMU_OK`) — Latest IMU sample valid
- **`EspToPiConfigAck::status` (`0` = `ACK_OK`):**
  - `0x01` (`ACK_ERR_VERSION`) — Protocol version mismatch
  - `0x02` (`ACK_ERR_BAD_PIN`) — Forbidden or out-of-range ESP32-S3 GPIO
  - `0x04` (`ACK_ERR_DUP_PIN`) — Duplicate GPIO assigned across functions
  - `0x08` (`ACK_ERR_IMU_INIT`) — IMU failed to probe/initialize (`imu_type` was not `none`)
  - `0x10` (`ACK_ERR_BAD_PARAM`) — Invalid `ticks_per_rev`, gain, sign, or timeout value

---

## 6. ESP32-S3 Dual-Core Execution Model

| Core | Task | Rate / Priority | Responsibilities |
| :---: | :--- | :--- | :--- |
| **Core 0** | `comms_imu_task` | `100 Hz` telemetry / Priority `2` | Reads USB-CDC COBS frames, handles `MSG_CONFIG` & IMU init, polls I2C IMU (`BNO055`, `ICM20948`, or `MPU6050`+Madgwick), sends `MSG_TELEMETRY` |
| **Core 1** | `control_task` | `100 Hz` (`vTaskDelayUntil`) / Priority `3` | Applies GPIO reconfig, samples 6 quadrature encoders (4× PCNT hardware units + 2× GPIO ISRs), runs low-pass velocity filter (`alpha = 0.35`), enforces watchdog, computes 6× PID+feedforward PWM (`20 kHz`, 10-bit LEDC) |

Shared state between Core 0 and Core 1 is synchronized with a FreeRTOS spinlock (`portMUX_TYPE g_shared_mux`).

---

## 7. Watchdogs & Safety Layers

Three independent safety layers protect the rover if software or wiring stalls:

1. **Controller Watchdog (`rocker_bogie_controller`):**  
   `cmd_vel_timeout: 0.5` s — if `/cmd_vel` goes silent for more than `0.5 s`, commanded wheel speeds drop to `0.0 rad/s`.
2. **Firmware Watchdog (`esp32_s3_firmware`):**  
   `cmd_timeout_ms: 300` ms — if `control_task` receives no valid `MSG_COMMAND` within `300 ms`, `g_motors.stop_all()` immediately zeros all 6 PWM outputs.
3. **Lost Telemetry Guard (`Esp32DriveImuHardware`):**  
   `max_comm_errors: 10` — after the first telemetry frame is seen, more than 10 consecutive `read()` cycles without valid telemetry return `return_type::ERROR` to `ros2_control`.
