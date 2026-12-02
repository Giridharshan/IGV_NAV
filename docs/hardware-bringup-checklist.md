# Hardware Bringup & Verification Checklist

Use this complete, end-to-end checklist when the **physical components arrive** (ESP32-S3, motor drivers, 6 drive motors with encoders, IMU, and Raspberry Pi). It takes you from a fresh Laptop + Raspberry Pi setup all the way through live wheel testing.

---

## Table of Contents

- [Step 1 — Laptop Setup: Clone & Flash ESP32-S3 Firmware](#step-1--laptop-setup-clone--flash-esp32-s3-firmware)
- [Step 2 — Raspberry Pi Setup: Sparse-Clone, Dependencies & Build](#step-2--raspberry-pi-setup-sparse-clone-dependencies--build)
- [Step 3 — Software Pre-Check on Pi (No Hardware Needed)](#step-3--software-pre-check-on-pi-no-hardware-needed)
- [Step 4 — Connect ESP32-S3 to Pi & Verify `/dev/ttyACM0`](#step-4--connect-esp32-s3-to-pi--verify-devttyacm0)
- [Step 5 — First Hardware Bringup & Handshake Check](#step-5--first-hardware-bringup--handshake-check)
- [Step 6 — Verify ROS 2 Topics, Rates & IMU](#step-6--verify-ros-2-topics-rates--imu)
- [Step 7 — Teleop Test: Motor Direction & Encoder Signs](#step-7--teleop-test-motor-direction--encoder-signs)
- [Step 8 — Encoder `ticks_per_rev` & Low-Level PID Values](#step-8--encoder-ticks_per_rev--low-level-pid-values)

---

## Step 1 — Laptop Setup: Clone & Flash ESP32-S3 Firmware

On your **laptop**, you only need `esp32_s3_firmware/` and PlatformIO (no ROS 2 required just to flash):

1. **Sparse-clone only the firmware folder:**
   ```bash
   mkdir -p ~/ros2_ws
   cd ~/ros2_ws

   git clone --filter=blob:none --sparse <YOUR_GITHUB_REPO_URL> IGV
   cd IGV
   git sparse-checkout set esp32_s3_firmware
   ```

2. **Install PlatformIO & serial permissions:**
   ```bash
   sudo apt update && sudo apt install -y pipx
   pipx install platformio
   pipx ensurepath
   sudo usermod -aG dialout $USER
   ```
   *(Log out and log back in after `dialout` / `pipx ensurepath`, or use the VS Code PlatformIO extension.)*

3. **Flash the ESP32-S3:**  
   Plug the USB cable into the ESP32-S3's **native USB-CDC port** (GPIO 19/20 on DevKitC-1, not the UART bridge port) and upload:
   ```bash
   cd ~/ros2_ws/IGV/esp32_s3_firmware
   pio run -e esp32-s3-devkitc-1 -t upload
   ```

4. Unplug the ESP32-S3 from your laptop—you will plug it into the Raspberry Pi in Step 4.

---

## Step 2 — Raspberry Pi Setup: Sparse-Clone, Dependencies & Build

On the **Raspberry Pi** (running Ubuntu 24.04 + ROS 2 Jazzy, via SSH from your laptop):

1. **Sparse-clone only the ROS 2 packages (skips `esp32_s3_firmware/` and PlatformIO):**
   ```bash
   mkdir -p ~/ros2_ws
   cd ~/ros2_ws

   git clone --filter=blob:none --sparse <YOUR_GITHUB_REPO_URL> IGV
   cd IGV
   git sparse-checkout set rocker_bogie_hardware rocker_bogie_control
   ```

2. **Install ROS 2 Jazzy build & runtime packages:**
   ```bash
   sudo apt update
   sudo apt install -y \
     python3-colcon-common-extensions \
     python3-pytest \
     libyaml-cpp-dev \
     ros-jazzy-ros2-control \
     ros-jazzy-ros2-controllers \
     ros-jazzy-controller-manager \
     ros-jazzy-joint-state-broadcaster \
     ros-jazzy-velocity-controllers \
     ros-jazzy-imu-sensor-broadcaster \
     ros-jazzy-robot-state-publisher \
     ros-jazzy-xacro \
     ros-jazzy-teleop-twist-keyboard
   ```

3. **Allow USB serial access on the Pi:**
   ```bash
   sudo usermod -aG dialout $USER
   ```
   *(Log out and log back in / reboot the Pi for `dialout` to apply.)*

4. **Build the workspace:**
   ```bash
   cd ~/ros2_ws/IGV
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

---

## Step 3 — Software Pre-Check on Pi (No Hardware Needed)

Verify the C++ protocol/PTY hardware plugin tests (`rocker_bogie_hardware`) and Python kinematics/node tests (`rocker_bogie_control`) pass before powering hardware:

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon test --packages-select rocker_bogie_hardware rocker_bogie_control
colcon test-result --verbose
```

Both `test_rocker_bogie_hardware` and `test_hardware_plugin` (Linux PTY emulator) run without a real ESP32-S3 attached.

---

## Step 4 — Connect ESP32-S3 to Pi & Verify `/dev/ttyACM0`

Plug the flashed ESP32-S3's **native USB-CDC port** into the Raspberry Pi, then check via SSH:

```bash
ls -l /dev/ttyACM*
```

- Confirm `/dev/ttyACM0` exists and belongs to `dialout`.
- If it enumerates as `/dev/ttyACM1` (or another index), update `serial_port` in `rocker_bogie_hardware/config/esp32_hardware_params.yaml`.

---

## Step 5 — First Hardware Bringup & Handshake Check

> [!WARNING]
> **Lift the rover off the ground** (all 6 wheels in the air) before powering motor drivers or launching `hardware.launch.py`.

<br>

1. **Bench testing without an IMU wired yet?**  
   Set `imu_type: "none"` in [`rocker_bogie_hardware/config/esp32_hardware_params.yaml`](../rocker_bogie_hardware/config/esp32_hardware_params.yaml); otherwise leave `"auto"` to probe `BNO055`, `ICM20948`, or `MPU6050/6500/9250`.

2. **Double-check wiring against `esp32_hardware_params.yaml`:**  
   Pin order is always `[FL, ML, RL, FR, MR, RR]`, and default I2C pins are `SDA=43, SCL=44`.  
   *(Note: on DevKitC-1 boards where an onboard USB-UART chip is wired to GPIO 43/44, move `i2c_sda_pin`/`i2c_scl_pin` to free GPIOs if I2C probing fails.)*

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

*(If using a BNO055 and the handshake times out—`BNO055::begin()` takes ~700 ms—increase `handshake_timeout_ms` in `esp32_hardware_params.yaml`, e.g., to `5000`.)*

---

## Step 6 — Verify ROS 2 Topics, Rates & IMU

Open a second SSH terminal on the Pi (or on your laptop over Wi-Fi with the same `ROS_DOMAIN_ID`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/IGV/install/setup.bash

# Confirm expected topics exist
ros2 topic list

# Confirm 100 Hz telemetry loop
ros2 topic hz /joint_states

# Inspect encoder positions/velocities and wheel commands
ros2 topic echo /joint_states
ros2 topic echo /wheel_controller/commands
```

- Check `ros2 topic list` for `/imu_broadcaster/imu` and `ros2 topic echo` it while tilting the PCB—verify orientation, angular velocity, and linear acceleration update smoothly.
- If the IMU axes don't match `base_link` (`+X` forward, `+Y` left, `+Z` up), adjust `imu_mount_rpy` in `esp32_hardware_params.yaml`.

---

## Step 7 — Teleop Test: Motor Direction & Encoder Signs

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

## Step 8 — Encoder `ticks_per_rev` & Low-Level PID Values

Once all 6 wheels spin forward and all 6 encoders count positive:

1. **Measure exact `ticks_per_rev`:**  
   Use the `ticks_per_rev: 6.2831853` (`2 * pi`) shortcut documented in **[Parameters & Tuning](parameters-and-tuning.md#b-measure-exact-ticks_per_rev)** so `/joint_states` reports raw encoder ticks per wheel revolution.
2. **Enter your tuned PID values:**  
   Once you tune `kp`, `ki`, `kd`, `kff`, and `pwm_min_duty` using your separate low-level PID test setup, put those values into `rocker_bogie_hardware/config/esp32_hardware_params.yaml` and relaunch `hardware.launch.py`.

---

**See Also:** [Setup on a Laptop](setup-laptop.md) · [Setup on a Raspberry Pi](setup-raspberry-pi.md) · [Communication & Protocol](communication-protocol.md) · [Conveniences, Testing & Troubleshooting](conveniences-and-testing.md)
