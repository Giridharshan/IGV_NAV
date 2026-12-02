# Conveniences, Testing & Troubleshooting

This guide summarizes the quality-of-life features ("easiness") built into `IGV_NAV`, how to run the hardware-free automated test suites, and how to quickly fix common bringup issues.

---

## Table of Contents

- [1. Built-In Conveniences ("Easiness" Features)](#1-built-in-conveniences-easiness-features)
- [2. Running Automated Tests](#2-running-automated-tests)
- [3. Troubleshooting Common Issues](#3-troubleshooting-common-issues)

---

## 1. Built-In Conveniences ("Easiness" Features)

### Zero-Reflash Firmware Reconfiguration
You do **not** need to edit C++ firmware headers or re-flash the ESP32-S3 when changing hardware wiring or tuning values.  
Editing `rocker_bogie_hardware/config/esp32_hardware_params.yaml` and relaunching `hardware.launch.py` pushes the new GPIO pins, motor/encoder signs, `ticks_per_rev`, PID gains, watchdog timeout, and IMU settings automatically via `MSG_CONFIG`.

---

### Automatic Recovery After ESP32-S3 Resets
If the ESP32-S3 browns out or resets while ROS 2 is already running, `Esp32DriveImuHardware::read()` notices `TELEM_FLAG_CONFIGURED == 0` or an `active_config_crc32` mismatch and **automatically re-sends `MSG_CONFIG`** so the microcontroller recovers without restarting `ros2_control`.

---

### Built-In ESP32-S3 GPIO Guardrails
Both `hardware_config.cpp` (before opening serial) and `protocol.cpp` (on the ESP32-S3 before configuring GPIOs) block invalid pin assignments:
- Native USB-CDC pins (`19`, `20`)
- Non-existent / SPI Flash / Octal PSRAM pins (`22–37`)
- Boot strapping pins (`0`, `3`, `45`, `46`)
- Duplicate pin numbers shared across PWM, DIR, encoders, or I2C

---

### Auto-Probing Multi-IMU & Bench-Test `"none"` Mode
- Setting `imu_type: "auto"` and `imu_i2c_addr: 0` automatically probes **BNO055** (`0x28`/`0x29`), **ICM20948** (`0x68`/`0x69`), and **MPU6050/6500/9250** (`0x68`/`0x69`).
- For MPU-series chips, the firmware includes a built-in **Madgwick AHRS filter** (`ImuManager::madgwick_update_imu()`) so it outputs full orientation quaternions too.
- Setting `imu_type: "none"` disables I2C probing cleanly when bench-testing motors without an IMU attached.
- Setting `imu_mount_rpy` rotates IMU data in software to match `imu_link`—no physical PCB remounting required.

---

### `2 * pi` Raw Encoder Tick Shortcut
Setting `ticks_per_rev: 6.2831853` in `esp32_hardware_params.yaml` makes `/joint_states` wheel `position` equal the **raw quadrature tick count**, making single-revolution calibration quick and exact.

---

### Hybrid 6-Encoder Hardware Support
Even though the ESP32-S3 only has **4 PCNT** hardware pulse-counter units, `EncoderBank` seamlessly runs wheels `0–3` on PCNT (with overflow tracking) and wheels `4–5` on dual-edge `IRAM_ATTR` GPIO interrupts—giving all 6 wheels full 4× quadrature decoding.

---

### Proportional Wheel Acceleration Slew Limiter & Steering Guard
- Setting `max_wheel_accel > 0` in `rover_params.yaml` slows peak wheel acceleration **proportionally across all 6 wheels**, keeping left/right turning speed ratios accurate during acceleration instead of distorting turns.
- When steering feedback is available, `steering_guard_enabled: true` smoothly scales or pauses wheel velocity whenever steering servos lag behind target angles (`steering_align_full_speed_tol` / `steering_align_hold_tol`).

---

### Hardware-Free Testing (Linux PTY + `pytest`)
You can validate the full C++ serial handshake, CRC verification, telemetry decoding, and `ros2_control` plugin lifecycle without plugging in an ESP32-S3—`test_hardware_plugin.cpp` opens a Linux pseudo-terminal (`openpty()`) and emulates the microcontroller on a background thread.

---

## 2. Running Automated Tests

### Python Kinematics & Controller Tests (`rocker_bogie_control`)

```bash
cd ~/ros2_ws/IGV/rocker_bogie_control
source /opt/ros/jazzy/setup.bash
pytest
```

*(Note: `test_kinematics.py` is pure Python and can run even without ROS sourced; `test_controller_node.py` requires ROS 2 Jazzy sourced for `rclpy` and message packages.)*

<br>

### Full Workspace `colcon test` (C++ GTest + Python + Linting)

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon test --packages-select rocker_bogie_hardware rocker_bogie_control
colcon test-result --verbose
```

Key C++ test targets in `rocker_bogie_hardware`:
- `test_rocker_bogie_hardware` (`test/test_protocol.cpp`) — COBS encode/decode, CRC-16/CRC-32, pin safety validation, YAML loading, IMU mount rotation
- `test_hardware_plugin` (`test/test_hardware_plugin.cpp`) — Full PTY handshake, `on_configure()`, `on_activate()`, `write()`, and `read()`

---

## 3. Troubleshooting Common Issues

| Symptom / Error | Likely Cause | Fix |
| :--- | :--- | :--- |
| `Failed to open '/dev/ttyACM0': Permission denied` | User not in `dialout` group | Run `sudo usermod -aG dialout $USER`, then log out and log back in |
| `Failed to open '/dev/ttyACM0': No such file or directory` | Cable on UART port instead of native USB-CDC port, or different device index | Plug into the ESP32-S3 native **USB** port and check `ls /dev/ttyACM*`; update `serial_port` in `esp32_hardware_params.yaml` |
| `ESP32-S3 rejected config ... ACK_ERR_IMU_INIT` | No IMU connected or wrong I2C pins/address | Set `imu_type: "none"` in `esp32_hardware_params.yaml` if testing without an IMU, or check `i2c_sda_pin`/`i2c_scl_pin` |
| `ESP32-S3 did not acknowledge configuration handshake` | Firmware not flashed, wrong port, serial monitor holding `/dev/ttyACM0`, or `BNO055` init exceeding `500 ms` per retry | Close serial monitors (`pio device monitor`), verify firmware upload, or raise `handshake_timeout_ms` (e.g. `5000`) for `BNO055` |
| Wheels twitch briefly then stop during keyboard teleop | `cmd_vel_timeout: 0.5` s (and MCU `300 ms`) watchdog triggered | **Hold down** the teleop key so keyboard repeat keeps publishing `/cmd_vel`, or test with `ros2 topic pub -r 10 /cmd_vel ...` |
| Standalone `control.launch.py` doesn't publish commands | `control.launch.py` defaults `use_sim_time` to `true` (waits for `/clock`) | Pass `use_sim_time:=false` when running without Gazebo |
| Turning commands don't steer corner wheels on hardware | Steering hardware controller is not wired into `hardware_controllers.yaml` / URDF yet | Expected in current drive+IMU bringup; `rocker_bogie_controller` still drives wheels (`require_joint_states_for_drive: false`). Note `/odom` currently also waits for steering joints in `/joint_states` |
| `colcon build --symlink-install` fails with `Errno 2` on `launch/` or `config/` | Switching a package from a previous non-symlink `colcon build` to `--symlink-install` | Run `rm -rf build/<pkg> install/<pkg>` once, then re-run `colcon build --symlink-install` |
