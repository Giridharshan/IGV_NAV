# Rocker-Bogie Rover Control & Navigation Stack

A modular **ROS 2 Jazzy** + **ESP32-S3** stack for a 6-wheel, 4-corner-steer rocker-bogie rover.

It covers the full pipeline from `/cmd_vel` and outdoor navigation (RealSense D435i, 3D EKF, RTAB-Map, Nav2) down to `ros2_control` drive/steering plugins and closed-loop wheel PID on the ESP32-S3.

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

1. **Robot Description (`rocker_bogie_description`)**  
   Standalone URDF/Xacro model with the 6 drive wheels, 4 corner steering pivots (`*_steer_joint_*`), and RealSense D435i / IMU frames.

2. **Kinematics & High-Level Control (`rocker_bogie_control`)**  
   Converts `/cmd_vel` (`Twist` or `TwistStamped`) into 6 wheel angular velocities and 4 Ackermann/point-turn steering angles, enforces steering-alignment & acceleration guards, and computes wheel odometry (`/odom`).

3. **`ros2_control` Hardware Plugins (`rocker_bogie_hardware`)**  
   - `Esp32DriveImuHardware`: pushes pins, signs, PID gains, and IMU config from YAML to the ESP32-S3 at startup and runs a 100 Hz `read()` / `write()` loop.  
   - `St3215SteeringHardware`: drives 4 Waveshare/Feetech ST3215 serial bus steering servos over `/dev/servo_bus` at 1 Mbps (enabled via `enable_steering:=true`).

4. **Perception, EKF, SLAM & Nav2 (`rocker_bogie_navigation`)**  
   Brings up the RealSense D435i + Madgwick IMU filter + `robot_localization` 3D EKF (`sensors_ekf.launch.py`), plus RTAB-Map RGB-D SLAM and outdoor Nav2 (`SmacPlannerHybrid` + `MPPIController`) via `slam_nav2.launch.py`.

5. **Real-Time Microcontroller Firmware (`esp32_s3_firmware`)**  
   Dual-core FreeRTOS loop on the ESP32-S3: Core 0 handles framed USB-CDC communication and optional I2C IMU polling, while Core 1 runs a 100 Hz closed-loop velocity PID + feedforward controller across 6 motors and 6 quadrature encoders.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Nav["rocker_bogie_navigation"]
        D435["RealSense D435i<br/>RGB-D + /camera/camera/imu"]
        IMU["imu_filter_madgwick<br/>/imu/data (200 Hz)"]
        EKF["robot_localization (EKF)<br/>/odometry/filtered + TF"]
        SLAM["rtabmap_slam<br/>/map + /cloud_map"]
        NAV2["Nav2 (SmacHybrid + MPPI)<br/>/cmd_vel"]
        D435 --> IMU --> EKF
        D435 --> SLAM
        D435 --> NAV2
        EKF --> SLAM --> NAV2
        EKF --> NAV2
    end

    subgraph Control["rocker_bogie_control"]
        CTRL["rocker_bogie_controller<br/>Ackermann + Point-Turn + Guard"]
    end

    subgraph Hardware["rocker_bogie_hardware (ros2_control 100 Hz)"]
        ESP_HW["Esp32DriveImuHardware<br/>/dev/ttyACM0 (USB-CDC COBS)"]
        ST_HW["St3215SteeringHardware<br/>/dev/servo_bus (1 Mbps)"]
    end

    subgraph Physical["Physical Hardware"]
        ESP["ESP32-S3<br/>6x Motor PID + Encoders"]
        ST["4x Waveshare ST3215<br/>Corner Steering Servos"]
    end

    DESC["rocker_bogie_description<br/>URDF/Xacro + D435i & Steering TF"] -.-> Hardware
    NAV2 -->|/cmd_vel| CTRL
    CTRL -->|/wheel_controller/commands| ESP_HW
    CTRL -->|/steering_controller/commands| ST_HW
    CTRL -->|/odom| EKF
    ESP_HW <--> ESP
    ST_HW <--> ST
```

<br>

> [!NOTE]
> **Steering Toggle:** `hardware.launch.py` defaults to `enable_steering:=false` (6-wheel differential mode) for initial bringup. Pass `enable_steering:=true` to enable the 4 ST3215 corner steering servos via `St3215SteeringHardware`.

---

## Repository Layout

| Folder | Build System | Purpose | Package Docs |
| :--- | :--- | :--- | :--- |
| `esp32_s3_firmware/` | PlatformIO (`espressif32`) | ESP32-S3 FreeRTOS motor PID, encoders, IMU, and USB-CDC binary protocol | [esp32_s3_firmware/README.md](esp32_s3_firmware/README.md) |
| `rocker_bogie_description/` | ROS 2 (`ament_cmake`) | Standalone URDF/Xacro geometry, steering pivots, and D435i mount | — |
| `rocker_bogie_hardware/` | ROS 2 (`ament_cmake`) | C++ `ros2_control` plugins (ESP32 drive/IMU + ST3215 steering) and bringup | [rocker_bogie_hardware/README.md](rocker_bogie_hardware/README.md) |
| `rocker_bogie_control/` | ROS 2 (`ament_python`) | Inverse kinematics, steering guard, rate limiter, odometry, and controller node | [rocker_bogie_control/README.md](rocker_bogie_control/README.md) |
| `rocker_bogie_navigation/` | ROS 2 (`ament_cmake`) | RealSense D435i, Madgwick IMU filter, 3D EKF, RTAB-Map SLAM, and outdoor Nav2 | — |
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
# Drive-only bringup (default)
ros2 launch rocker_bogie_hardware hardware.launch.py

# With 4-corner ST3215 steering + external EKF publishing odom TF
ros2 launch rocker_bogie_hardware hardware.launch.py enable_steering:=true publish_odom_tf:=false
```

<br>

### 4. Launch Sensors, EKF, SLAM & Nav2 (Second Terminal)

```bash
# D435i + Madgwick + 3D EKF only
ros2 launch rocker_bogie_navigation sensors_ekf.launch.py

# Full RTAB-Map SLAM + Outdoor Nav2 (add launch_nav2:=false for mapping only)
ros2 launch rocker_bogie_navigation slam_nav2.launch.py
```

<br>

### 5. Teleoperate (Third Terminal)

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

## Validation Status

- **Bench-verified:** `rocker_bogie_hardware` C++ PTY tests (ESP32-S3 + ST3215), `rocker_bogie_control` kinematics/node `pytest` suite, live D435i + Madgwick (`/imu/data` at 200 Hz), and RTAB-Map/Nav2 (`SmacPlannerHybrid` + `MPPIController`) launch smoke check.
- **Pending chassis fabrication:** full-rover `/odometry/filtered` drive test, ST3215 `center_ticks` calibration, and outdoor Nav2 field tuning.
