# `rocker_bogie_hardware`

ROS 2 Jazzy (`ament_cmake`) `ros2_control` `SystemInterface` plugin, binary serial driver, URDF/xacro description, and bringup launch for the 6-wheel + IMU ESP32-S3 rover hardware.

> **Main Docs:** [Repository Home](../README.md) · [New-Device Setup](../docs/setup-new-device.md) · [Communication Protocol](../docs/communication-protocol.md) · [Parameters & Tuning](../docs/parameters-and-tuning.md)

---

## What It Provides

- **`Esp32DriveImuHardware` (`hardware_interface::SystemInterface`)** exported via `pluginlib` (`rocker_bogie_hardware.xml`)
- **Zero-reflash startup handshake:** parses `config/esp32_hardware_params.yaml` in `on_init()`, validates ESP32-S3 GPIO safety, pushes `PiToEspConfig` during `on_configure()`, and verifies the `config_crc32` ACK
- **100 Hz `read()` / `write()` loop:** sends `PiToEspCommand` wheel velocity targets and reads `EspToPiTelemetry` (6 wheel positions/velocities + 10-channel IMU state rotated by `imu_mount_rpy`), with automatic re-config recovery if the ESP32 resets
- **Complete Bringup:** `launch/hardware.launch.py` starts `robot_state_publisher`, `ros2_control_node`, `joint_state_broadcaster`, `wheel_controller`, `imu_broadcaster`, and optionally `rocker_bogie_control`

---

## Package Layout

| Path | Purpose |
| :--- | :--- |
| `include/rocker_bogie_hardware/` | Public headers (`esp32_drive_imu_hardware.hpp`, `hardware_config.hpp`, `protocol.hpp`, `serial_port.hpp`) |
| `src/` | Plugin lifecycle, YAML loader/validator, COBS/CRC codec, and POSIX termios USB-CDC driver |
| `config/esp32_hardware_params.yaml` | Serial, GPIO pins, `ticks_per_rev`, signs, PID gains, watchdog, and IMU settings |
| `config/hardware_controllers.yaml` | `controller_manager` (`100 Hz`), `joint_state_broadcaster`, `wheel_controller`, `imu_broadcaster` |
| `urdf/rover.urdf.xacro` & `urdf/rover.ros2_control.xacro` | Rover physical geometry and `<ros2_control>` joint/sensor interface declarations |
| `launch/hardware.launch.py` | Full hardware bringup launch file |
| `test/test_protocol.cpp` & `test/test_hardware_plugin.cpp` | Unit tests for framing/CRC/YAML plus full PTY-emulated `ros2_control` plugin test |

---

## Usage

### Launch Hardware + Controller

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rocker_bogie_hardware hardware.launch.py
```

<br>

### Common Launch Arguments

```bash
# Use a custom hardware calibration YAML
ros2 launch rocker_bogie_hardware hardware.launch.py \
  hardware_params_file:=/path/to/custom_esp32_params.yaml

# Launch hardware drivers only (without rocker_bogie_controller)
ros2 launch rocker_bogie_hardware hardware.launch.py launch_control_node:=false
```

---

## Running Tests

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon test --packages-select rocker_bogie_hardware
colcon test-result --verbose
```

Both `test_rocker_bogie_hardware` and `test_hardware_plugin` (Linux PTY emulator) run **without requiring a physical ESP32-S3**.
