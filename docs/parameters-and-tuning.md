# Parameters & Tuning Guide

Because hardware configuration is pushed from the ROS 2 host to the ESP32-S3 on startup, **almost all rover tuning is done in YAML files** without recompiling or re-flashing the microcontroller.

---

## Table of Contents

- [1. Configuration Files Overview](#1-configuration-files-overview)
- [2. Launch Argument Overrides](#2-launch-argument-overrides)
- [3. Hardware & Firmware Parameters (`esp32_hardware_params.yaml`)](#3-hardware--firmware-parameters-esp32_hardware_paramsyaml)
- [4. Kinematics & Controller Parameters (`rover_params.yaml`)](#4-kinematics--controller-parameters-rover_paramsyaml)
- [5. `ros2_control` & URDF Files](#5-ros2_control--urdf-files)
- [6. Step-by-Step Calibration Workflows](#6-step-by-step-calibration-workflows)

---

## 1. Configuration Files Overview

| File | Controls | Requires Rebuild? |
| :--- | :--- | :--- |
| [`rocker_bogie_hardware/config/esp32_hardware_params.yaml`](../rocker_bogie_hardware/config/esp32_hardware_params.yaml) | Serial port, ESP32-S3 GPIOs, encoder ticks, motor/encoder signs, PID gains, watchdog, IMU settings | No with `--symlink-install` (else `colcon build`) |
| [`rocker_bogie_control/config/rover_params.yaml`](../rocker_bogie_control/config/rover_params.yaml) | Rover geometry (`d1..d4`, `wheel_radius`), Ackermann limits, topics, steering guard, odometry/TF | No with `--symlink-install` (else `colcon build`) |
| [`rocker_bogie_hardware/config/hardware_controllers.yaml`](../rocker_bogie_hardware/config/hardware_controllers.yaml) | `controller_manager` rate (`100 Hz`), `wheel_controller`, `imu_broadcaster` | No with `--symlink-install` |
| [`rocker_bogie_control/config/controllers.yaml`](../rocker_bogie_control/config/controllers.yaml) | Controller config including `steering_controller` (for full 6-drive / 4-steer setup) | No with `--symlink-install` |
| [`rocker_bogie_hardware/urdf/rover.urdf.xacro`](../rocker_bogie_hardware/urdf/rover.urdf.xacro) | Physical URDF link dimensions and wheel joint definitions | No with `--symlink-install` |

> **Tip:** Building once with `colcon build --symlink-install` lets YAML/launch/Python edits take effect on the next `ros2 launch` without rebuilding.

---

## 2. Launch Argument Overrides

You can override key settings directly on the command line without editing YAML files.

### `rocker_bogie_hardware/launch/hardware.launch.py`

| Argument | Default | Example / Use Case |
| :--- | :--- | :--- |
| `hardware_params_file` | `config/esp32_hardware_params.yaml` | Point to a custom robot YAML: `hardware_params_file:=/path/to/my_rover.yaml` |
| `controllers_file` | `config/hardware_controllers.yaml` | Swap `ros2_control` controller configuration |
| `launch_control_node` | `true` | Set `false` to launch only `ros2_control` + drivers without `rocker_bogie_controller` |
| `use_sim_time` | `false` | Passed down to `control.launch.py` |

### `rocker_bogie_control/launch/control.launch.py`

| Argument | Default | Example / Use Case |
| :--- | :--- | :--- |
| `params_file` | `config/rover_params.yaml` | Load alternate kinematics/odometry parameters |
| `use_sim_time` | `true` | **Pass `use_sim_time:=false`** when running standalone without Gazebo `/clock` |
| `cmd_vel_topic` | `/cmd_vel` | Remap input twist topic (e.g., `cmd_vel_topic:=/cmd_vel_nav`) |
| `use_stamped_vel` | `false` | Set `true` if Nav2 or teleop publishes `geometry_msgs/msg/TwistStamped` |

---

## 3. Hardware & Firmware Parameters (`esp32_hardware_params.yaml`)

### Serial & Link Settings

| Key | Default | Description |
| :--- | :--- | :--- |
| `serial_port` | `"/dev/ttyACM0"` | USB-CDC serial device path |
| `baud_rate` | `921600` | Termios baud (`9600`, `57600`, `115200`, `230400`, `460800`, `921600`) |
| `handshake_timeout_ms` | `2000` | Total timeout across 4 `MSG_CONFIG` retries |
| `max_comm_errors` | `10` | Consecutive missed telemetry cycles before hardware error |

<br>

### GPIO Pin Assignments (Order: `[FL, ML, RL, FR, MR, RR]`)

| Key | Default | Notes |
| :--- | :--- | :--- |
| `pwm_pins` | `[4, 5, 6, 7, 15, 16]` | 20 kHz, 10-bit LEDC PWM outputs |
| `dir_pins` | `[17, 18, 8, 9, 10, 11]` | Motor driver direction digital outputs |
| `enc_a_pins` | `[1, 41, 39, 38, 13, 21]` | Quadrature A channels (indices `0..3` use PCNT; `4..5` use GPIO ISRs) |
| `enc_b_pins` | `[2, 42, 40, 12, 14, 47]` | Quadrature B channels |
| `i2c_sda_pin` / `i2c_scl_pin` | `43` / `44` | I2C bus pins for IMU (validated when `imu_type != "none"`) |

> [!CAUTION]
> **Forbidden ESP32-S3 GPIOs:** Both host and firmware reject `19`, `20` (USB-CDC D-/D+), `22–37` (non-existent / SPI Flash / Octal PSRAM), `0`, `3`, `45`, `46` (boot strapping), and any duplicate pin numbers.

<br>

### Calibration, Motor PID & IMU Settings

| Key | Default | Range / Meaning |
| :--- | :--- | :--- |
| `ticks_per_rev` | `3007.2` | 4× quadrature ticks per full wheel output revolution (`> 0`) |
| `motor_dir_sign` | `[1, 1, 1, 1, 1, 1]` | `+1` or `-1` per wheel to make positive velocity roll forward (`+X`) |
| `encoder_sign` | `[1, 1, 1, 1, 1, 1]` | `+1` or `-1` per wheel to make forward wheel motion count positive ticks |
| `kp`, `ki`, `kd`, `kff` | `0.12`, `0.35`, `0.002`, `0.04` | Shared velocity PID + feedforward gains (`>= 0`) |
| `pwm_min_duty` | `0.06` | Static-friction kick added when duty is non-zero (`[0.0, 0.5]`) |
| `cmd_timeout_ms` | `300` | ESP32 motor watchdog timeout in ms (`(0, 10000]`) |
| `imu_type` | `"auto"` | `"auto"`, `"mpu6050"` (also `"mpu6500"`, `"mpu9250"`), `"bno055"`, `"icm20948"`, or `"none"` |
| `imu_i2c_addr` | `0` | `0` = probe default addresses (`0x28`/`0x29` for BNO055; `0x68`/`0x69` for ICM/MPU), or set decimal I2C addr (e.g., `104` for `0x68`) |
| `imu_gyro_bias` | `[0.0, 0.0, 0.0]` | Subtracted gyro bias `[rad/s]` in PCB frame |
| `imu_accel_bias` | `[0.0, 0.0, 0.0]` | Subtracted accel bias `[m/s^2]` in PCB frame |
| `imu_mount_rpy` | `[0.0, 0.0, 0.0]` | `[roll, pitch, yaw]` `[rad]` of IMU PCB relative to `imu_link` (applied on host) |

---

## 4. Kinematics & Controller Parameters (`rover_params.yaml`)

All parameters sit under `rocker_bogie_controller.ros__parameters`:

### Rover Geometry (`rover.*`)

| Key | Default | Meaning |
| :--- | :--- | :--- |
| `rover.d1` | `0.177` m | Half-track from centerline to corner steering pivots |
| `rover.d2` | `0.310` m | Longitudinal distance from middle axle to rear pivots |
| `rover.d3` | `0.274` m | Longitudinal distance from middle axle to front pivots |
| `rover.d4` | `0.253` m | Half-track from centerline to middle wheels |
| `rover.wheel_radius` | `0.075` m | Drive wheel radius |
| `rover.min_turning_radius` | `0.45` m | Minimum Ackermann radius (must exceed `d1`) |
| `rover.max_turning_radius` | `25.0` m | Curves flatter than this snap to straight driving |
| `rover.max_steering_angle` | `1.15` rad | Corner servo travel limit (~65.9 deg) |
| `rover.max_wheel_angular_vel` | `23.35` rad/s | Max wheel speed (~223 RPM; `~1.75 m/s` at `0.075 m` radius) |
| `rover.linear_deadband` | `0.001` m/s | Threshold below which `linear.x` is treated as `0` |
| `rover.angular_deadband` | `0.001` rad/s | Threshold below which `angular.z` is treated as `0` |

> **Important:** If you change `d1`, `d2`, `d3`, `d4`, or `wheel_radius`, update the matching `<xacro:property>` values at the top of `rocker_bogie_hardware/urdf/rover.urdf.xacro` as well.

<br>

### Topics, Joint Mapping, Guards & Odometry

| Key | Default | Description |
| :--- | :--- | :--- |
| `cmd_vel_topic` | `"/cmd_vel"` | Input velocity command topic |
| `use_stamped_vel` | `false` | `false` = `Twist`, `true` = `TwistStamped` |
| `wheel_commands_topic` | `"/wheel_controller/commands"` | Output 6-element `Float64MultiArray` |
| `steering_commands_topic` | `"/steering_controller/commands"` | Output 4-element `Float64MultiArray` |
| `wheel_direction_signs` | `[1.0, 1.0, 1.0, 1.0, 1.0, 1.0]` | Controller-level sign multipliers |
| `steering_direction_signs` | `[1.0, 1.0, 1.0, 1.0]` | Steering command & feedback sign multipliers |
| `control_rate_hz` | `50.0` | Command publish loop rate |
| `cmd_vel_timeout` | `0.5` s | Drops wheel speeds to `0` when `/cmd_vel` stops arriving |
| `center_steering_on_stop` | `false` | `true` returns steering to `0` on stop; `false` holds last angle |
| `max_wheel_accel` | `0.0` rad/s² | `0.0` disables slew limit; `> 0` scales all 6 wheels proportionally |
| `steering_guard_enabled` | `true` | Scales/holds wheel velocity when steering error is high |
| `steering_align_full_speed_tol` | `0.08` rad | Full wheel speed within ~4.6 deg error |
| `steering_align_hold_tol` | `0.30` rad | Hold wheel speed at `0` above ~17.2 deg error |
| `require_joint_states_for_drive` | `false` | `true` waits for steering `/joint_states` before driving |
| `enable_odometry` | `true` | Publishes 6-wheel least-squares RK2 `/odom` |
| `publish_tf` | `true` | Broadcasts `odom -> base_footprint`; set `false` when using an EKF |

---

## 5. `ros2_control` & URDF Files

- **`hardware_controllers.yaml`:** Configures `controller_manager` at `100 Hz` with `joint_state_broadcaster`, `wheel_controller` (`JointGroupVelocityController`), and `imu_broadcaster` (`IMUSensorBroadcaster` for `imu_sensor` in `imu_link`).
- **`rover.ros2_control.xacro`:** Binds the 6 wheel joints (`velocity` command, `position` + `velocity` state) and `imu_sensor` (10 state interfaces) to `rocker_bogie_hardware/Esp32DriveImuHardware`.

---

## 6. Step-by-Step Calibration Workflows

### A. Verify `motor_dir_sign` and `encoder_sign`

1. Lift all 6 wheels off the floor and launch `hardware.launch.py`.
2. Command a slow forward drive:
   ```bash
   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}"
   ```
3. Check wheel rotation visually: any wheel spinning backward needs its entry flipped (`1` ↔ `-1`) in `motor_dir_sign`.
4. Echo `/joint_states` while wheels roll forward: any wheel with negative velocity / decreasing position needs its entry flipped in `encoder_sign`.

<br>

### B. Measure Exact `ticks_per_rev`

1. Temporarily set `ticks_per_rev: 6.2831853` (`2 * pi`) in `esp32_hardware_params.yaml`.
2. Launch `hardware.launch.py` and echo `/joint_states`—because `ticks_to_radians` computes `ticks * (2 * pi / ticks_per_rev)`, the reported `position` now equals **raw cumulative encoder ticks** directly.
3. Mark a wheel, rotate it exactly `1` full revolution (or `10` revolutions and divide by `10` for higher precision), and put that tick count into `ticks_per_rev`.

<br>

### C. Tune PID + Feedforward (`MotorPidBank`)

Inside `esp32_s3_firmware/src/motor_pid.cpp`, motor duty is computed as:

```text
duty = kff * target + kp * error + ki * integral - kd * d(measured)/dt  (+ pwm_min_duty kick)
```

1. **Start with `kff` (`kp=0, ki=0, kd=0`):** Adjust `kff` so open-loop speed roughly matches target `rad/s`.
2. **Set `pwm_min_duty` (`0.04–0.12`):** Raise just enough so wheels overcome static friction at low speed commands without buzzing at `0`.
3. **Add `kp` and `ki`:** Increase `kp` for fast load response, then `ki` to remove steady-state velocity droop.
4. **Add small `kd` if needed:** Dampens overshoot (derivative acts on measured velocity, avoiding setpoint-step spikes).

> **Tip:** Follow **[Hardware Bringup & Verification Checklist](hardware-bringup-checklist.md)** when bringing up physical motors and encoders for the first time.

<br>

### D. Calibrate IMU Bias & Mounting Orientation

- **Static Bias:** With the rover stationary on a flat surface, record average gyro (`rad/s`) and accel deviation from `[0, 0, +9.80665]` in the PCB's frame, then enter them into `imu_gyro_bias` and `imu_accel_bias`.
- **Mounting Rotation:** If the IMU PCB is rotated relative to ROS `base_link`/`imu_link` (`+X` forward, `+Y` left, `+Z` up), set `imu_mount_rpy: [roll, pitch, yaw]` in radians—`apply_imu_mount_rotation()` transforms quaternion, gyro, and accel automatically on the host.
