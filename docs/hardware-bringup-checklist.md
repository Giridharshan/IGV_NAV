# Hardware Bringup & Verification Checklist

Use this step-by-step checklist when the **physical components arrive** (ESP32-S3, motor drivers, 6 drive motors with encoders, IMU, and Raspberry Pi) to verify each communication layer in order—from software tests down to live wheels.

---

## Table of Contents

- [Step 0 — Automated Software Tests (No Hardware Needed)](#step-0--automated-software-tests-no-hardware-needed)
- [Step 1 — Flash ESP32-S3 Firmware (On Laptop)](#step-1--flash-esp32-s3-firmware-on-laptop)
- [Step 2 — Verify USB-CDC Connection on Raspberry Pi](#step-2--verify-usb-cdc-connection-on-raspberry-pi)
- [Step 3 — First Hardware Bringup & Handshake Check](#step-3--first-hardware-bringup--handshake-check)
- [Step 4 — Verify ROS 2 Topics, Rates & IMU](#step-4--verify-ros-2-topics-rates--imu)
- [Step 5 — Teleop Test: Motor Direction & Encoder Signs](#step-5--teleop-test-motor-direction--encoder-signs)
- [Step 6 — Encoder Ticks & PID Tuning](#step-6--encoder-ticks--pid-tuning)

---

## Step 0 — Automated Software Tests (No Hardware Needed)

Verify the C++ protocol/PTY hardware plugin tests (`rocker_bogie_hardware`) and Python kinematics/node tests (`rocker_bogie_control`) before connecting any hardware:

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon test --packages-select rocker_bogie_hardware rocker_bogie_control
colcon test-result --verbose
```

Both `test_rocker_bogie_hardware` and `test_hardware_plugin` (Linux PTY emulator) should pass with zero hardware attached.

---

## Step 1 — Flash ESP32-S3 Firmware (On Laptop)

> See **[Setup on a Laptop](setup-laptop.md)** for PlatformIO setup details.

1. Connect the **ESP32-S3** to your laptop using its **native USB-CDC port** (GPIO 19/20 on DevKitC-1, not the UART bridge port).
2. Flash the firmware once:
   ```bash
   cd ~/ros2_ws/IGV/esp32_s3_firmware
   pio run -e esp32-s3-devkitc-1 -t upload
   ```
3. Unplug from the laptop and connect the ESP32-S3's native USB-CDC port to the **Raspberry Pi**.

---

## Step 2 — Verify USB-CDC Connection on Raspberry Pi

On the Raspberry Pi (via SSH):

```bash
ls -l /dev/ttyACM*
```

- Confirm `/dev/ttyACM0` exists and your user belongs to `dialout` (`groups` should include `dialout`; if not, run `sudo usermod -aG dialout $USER` and log out/in).
- If it appears as `/dev/ttyACM1` (or another index), update `serial_port` in `rocker_bogie_hardware/config/esp32_hardware_params.yaml`.

---

## Step 3 — First Hardware Bringup & Handshake Check

> [!WARNING]
> **Lift the rover off the ground** (all 6 wheels in the air) before powering motor drivers or launching `hardware.launch.py`.

<br>

1. **Bench testing without an IMU wired yet?**  
   Set `imu_type: "none"` in [`rocker_bogie_hardware/config/esp32_hardware_params.yaml`](../rocker_bogie_hardware/config/esp32_hardware_params.yaml); otherwise leave `"auto"` to probe `BNO055`, `ICM20948`, or `MPU6050/6500/9250`.

2. **Double-check wiring against `esp32_hardware_params.yaml`:**  
   Pin order is always `[FL, ML, RL, FR, MR, RR]` (and `I2C SDA=43, SCL=44` by default).

3. **Launch on the Raspberry Pi:**
   ```bash
   cd ~/ros2_ws/IGV
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 launch rocker_bogie_hardware hardware.launch.py
   ```

4. **Check for successful handshake logs:**
   ```text
   ESP32-S3 configured (CRC32=0x..., IMU=... @ 0x...)
   ESP32-S3 drive hardware activated
   ```

*(If it reports `ACK_ERR_IMU_INIT`, verify I2C wiring/pull-ups or temporarily set `imu_type: "none"`.)*

---

## Step 4 — Verify ROS 2 Topics, Rates & IMU

Open a second terminal (on the Pi via SSH, or on your laptop over Wi-Fi with the same `ROS_DOMAIN_ID`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/IGV/install/setup.bash

# Confirm expected topics exist
ros2 topic list

# Confirm 100 Hz telemetry loop
ros2 topic hz /joint_states

# Inspect encoder positions/velocities, wheel commands, and odometry
ros2 topic echo /joint_states
ros2 topic echo /odom
```

- Check `ros2 topic list` for the `imu_broadcaster` topic and `ros2 topic echo` it while tilting the PCB—verify orientation quaternion, angular velocity, and linear acceleration update smoothly.
- If the IMU axes don't match `base_link` (`+X` forward, `+Y` left, `+Z` up), adjust `imu_mount_rpy` in `esp32_hardware_params.yaml`.

---

## Step 5 — Teleop Test: Motor Direction & Encoder Signs

With **all 6 wheels still lifted off the floor**, run keyboard teleop in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

1. **Press and hold `i` (forward)**—check each wheel `[FL, ML, RL, FR, MR, RR]` physically:
   - Any wheel spinning **backward** needs its entry flipped (`1` ↔ `-1`) in `motor_dir_sign` inside `esp32_hardware_params.yaml`.
2. **Echo `/joint_states` while holding `i`:**
   - All 6 wheel `velocity` values should be **positive** (`> 0`) and `position` values increasing.
   - Any wheel reporting **negative** velocity when spinning forward needs its entry flipped (`1` ↔ `-1`) in `encoder_sign`.
3. **Release the key:**
   - All 6 wheels should stop within **`0.5 s`** (`cmd_vel_timeout` + ESP32 `300 ms` watchdog).
4. **Alternative steady bench command** (useful if checking signs without holding a keyboard key):
   ```bash
   ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.15}, angular: {z: 0.0}}"
   ```
   *(Press `Ctrl+C` to stop.)*

---

## Step 6 — Encoder Ticks & PID Tuning

Once all 6 wheels spin forward and all 6 encoders count positive:

1. **Measure exact `ticks_per_rev`:**  
   Use the `ticks_per_rev: 6.2831853` (`2 * pi`) shortcut documented in **[Parameters & Tuning](parameters-and-tuning.md#b-measure-exact-ticks_per_rev)** so `/joint_states` outputs raw encoder ticks per wheel turn.
2. **Tune velocity PID + feedforward (`kff`, `pwm_min_duty`, `kp`, `ki`, `kd`):**  
   Follow **[Tune PID + Feedforward](parameters-and-tuning.md#c-tune-pid--feedforward-motorpidbank)**, updating `esp32_hardware_params.yaml` on the Pi and restarting `hardware.launch.py` after edits (no ESP32 reflash required).

---

**See Also:** [Communication & Protocol](communication-protocol.md) · [Parameters & Tuning](parameters-and-tuning.md) · [Conveniences, Testing & Troubleshooting](conveniences-and-testing.md)
