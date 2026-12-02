# Rocker-Bogie Rover Control & ESP32-S3 Hardware Stack

A modular **ROS 2 Jazzy** + **ESP32-S3** robotics stack for a 6-wheel rocker-bogie rover.

It bridges high-level `/cmd_vel` velocity commands all the way down to closed-loop wheel PID control, quadrature encoder feedback, and I2C IMU sensing over a reliable binary USB-CDC link—with **zero-reflash YAML configuration**.

---

## Table of Contents

- [What This Repository Does](#what-this-repository-does)
- [System Architecture](#system-architecture)
- [Repository Layout](#repository-layout)
- [Documentation Guides (`docs/`)](#documentation-guides-docs)
- [Quick Start](#quick-start)
- [Built-In Conveniences](#built-in-conveniences)
- [Planned / Next Steps](#planned--next-steps)

---

## What This Repository Does

This workspace splits the rover stack into three clean layers:

1. **Kinematics & High-Level Control (`rocker_bogie_control`)**  
   Converts `/cmd_vel` (`Twist` or `TwistStamped`) into 6 wheel angular velocities and 4 Ackermann/point-turn steering angles, enforces steering-alignment & acceleration guards, and computes wheel odometry (`/odom` + TF).

2. **`ros2_control` Hardware Plugin & Bringup (`rocker_bogie_hardware`)**  
   Pushes GPIO pins, motor/encoder direction signs, PID gains, and IMU configuration from YAML to the ESP32-S3 at startup, then runs a 100 Hz `read()` / `write()` loop exposing all 6 wheels and the IMU to `ros2_control`.

3. **Real-Time Microcontroller Firmware (`esp32_s3_firmware`)**  
   Runs a dual-core FreeRTOS loop on an ESP32-S3: Core 0 handles framed USB-CDC communication and I2C IMU polling, while Core 1 runs a deterministic 100 Hz closed-loop velocity PID + feedforward controller across 6 motors and 6 quadrature encoders.

---

## System Architecture

![System Architecture](docs/images/system-architecture.svg)

<br>

> [!NOTE]
> **Current Hardware Scope:** `rocker_bogie_hardware` currently wires the **6 drive wheels** (`wheel_controller`) and **IMU** (`imu_broadcaster`) into `ros2_control`. `rocker_bogie_control` already calculates and publishes `/steering_controller/commands` alongside `/wheel_controller/commands` so 4-corner steering servos can be added cleanly later.

---

## Repository Layout

| Folder | Build System | Purpose | Package Docs |
| :--- | :--- | :--- | :--- |
| `esp32_s3_firmware/` | PlatformIO (`espressif32`) | ESP32-S3 FreeRTOS motor PID, encoders, IMU, and USB-CDC binary protocol | [esp32_s3_firmware/README.md](esp32_s3_firmware/README.md) |
| `rocker_bogie_hardware/` | ROS 2 (`ament_cmake`) | C++ `ros2_control` `SystemInterface`, serial driver, URDF/xacro, and bringup launch | [rocker_bogie_hardware/README.md](rocker_bogie_hardware/README.md) |
| `rocker_bogie_control/` | ROS 2 (`ament_python`) | Inverse kinematics, steering guard, rate limiter, odometry, and controller node | [rocker_bogie_control/README.md](rocker_bogie_control/README.md) |
| `docs/` | Markdown | Dedicated guides for new-device setup, protocol, tuning, and conveniences | [docs/](docs/setup-new-device.md) |

---

## Documentation Guides (`docs/`)

Each topic has its own dedicated guide inside `docs/` so you can jump straight to what you need:

| Guide | What You Will Learn |
| :--- | :--- |
| **[Setup on a New Device](docs/setup-new-device.md)** | Full single-machine setup: ROS 2 Jazzy, PlatformIO ESP32-S3 flashing, `colcon build`, and teleop |
| **[Setup on a Raspberry Pi (No ESP32 Firmware)](docs/setup-raspberry-pi.md)** | Sparse-clone **only** the ROS 2 packages onto the onboard Pi (runs nav + hardware; skips `esp32_s3_firmware/` and PlatformIO) |
| **[Setup on a Laptop (Flash + SSH / ROS 2 Tools)](docs/setup-laptop.md)** | Sparse-clone firmware on your laptop for PlatformIO flashing, plus SSH + standard Wi-Fi teleop/topic tools |
| **[Hardware Bringup Checklist](docs/hardware-bringup-checklist.md)** | Step-by-step bench verification for teammates when hardware arrives (flash, serial, topics, wheel/encoder signs) |
| **[Communication & Protocol](docs/communication-protocol.md)** | End-to-end ROS 2 topic flow, USB-CDC COBS framing, CRC-16/CRC-32 integrity, startup handshake, auto-recovery, and watchdogs |
| **[Parameters & Tuning](docs/parameters-and-tuning.md)** | Full breakdown of every YAML parameter, launch overrides, encoder/motor calibration, PID tuning, and IMU offsets |
| **[Conveniences, Testing & Troubleshooting](docs/conveniences-and-testing.md)** | Built-in quality-of-life features ("easiness"), hardware-free PTY & unit tests, and quick fixes for common issues |

---

## Quick Start

> **Two-device workflow (Laptop + Raspberry Pi)?**  
> Use **[Setup on a Laptop](docs/setup-laptop.md)** to flash `esp32_s3_firmware` with PlatformIO and teleop/monitor over Wi-Fi alongside SSH, while the Pi uses **[Setup on a Raspberry Pi](docs/setup-raspberry-pi.md)** to run the full ROS 2 + navigation stack without PlatformIO.  
> First time bringing up physical hardware? Follow the **[Hardware Bringup Checklist](docs/hardware-bringup-checklist.md)**. For a single-machine setup, see **[Setup on a New Device](docs/setup-new-device.md)**.

### 1. Flash the ESP32-S3 (once)

```bash
cd esp32_s3_firmware
pio run -e esp32-s3-devkitc-1 -t upload
```

<br>

### 2. Build the ROS 2 Workspace

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

<br>

### 3. Launch Hardware + Controller

```bash
ros2 launch rocker_bogie_hardware hardware.launch.py
```

<br>

### 4. Teleoperate from a Second Terminal

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

> Hold the movement key down while driving—the controller enforces a `0.5 s` `/cmd_vel` watchdog timeout and stops the wheels automatically when commands stop arriving.

---

## Built-In Conveniences

A few highlights designed to save hardware iteration time (see **[Conveniences, Testing & Troubleshooting](docs/conveniences-and-testing.md)** for details):

- **Zero-reflash configuration:** GPIO pins, motor/encoder signs, PID gains, and IMU type are pushed from YAML to the ESP32-S3 on startup—edit `esp32_hardware_params.yaml` and relaunch without re-flashing.
- **Brownout / reset auto-recovery:** If the ESP32-S3 resets mid-run, the host detects the CRC-32 mismatch and automatically re-sends configuration.
- **ESP32-S3 GPIO safety checks:** Unsafe pins (USB-CDC, Flash/PSRAM, boot strapping) and duplicate pin assignments are rejected before energizing motors.
- **Auto-probing multi-IMU driver:** Supports `BNO055`, `ICM20948`, and `MPU6050/6500/9250` automatically—plus `imu_type: "none"` for bench testing without an IMU.
- **Hardware-free test suite:** Includes Linux PTY emulation tests for the C++ `ros2_control` plugin and `pytest` suites for kinematics and controller logic.

---

## Planned / Next Steps

- **4-Wheel Steering Servo Integration:** Add a steering hardware interface / controller subscribing to `/steering_controller/commands` and publishing steering positions into `/joint_states` so the rover transitions from fixed-wheel differential turning to full Ackermann and point-turn steering.
- **Sensor Fusion & Navigation (Nav2 / EKF):** Fuse `/odom` and `imu_broadcaster` telemetry via `robot_localization` (`publish_tf: false` in `rover_params.yaml`) and integrate Nav2 autonomous navigation.
