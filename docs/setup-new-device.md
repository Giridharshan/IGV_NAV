# Setup on a New Device

This guide walks you through setting up the full `IGV_NAV` stack on a fresh Ubuntu machine and flashing the ESP32-S3 microcontroller for the first time.

> [!TIP]
> **Using a Laptop + Raspberry Pi Split?**  
> - **On the Raspberry Pi (runs ROS 2 + Navigation):** Use **[Setup on a Raspberry Pi (ROS 2 Only)](setup-raspberry-pi.md)** to sparse-clone only `rocker_bogie_hardware` and `rocker_bogie_control`—no PlatformIO needed on the Pi.  
> - **On your Laptop (PlatformIO Flash + SSH / Wi-Fi Tools):** Use **[Setup on a Laptop](setup-laptop.md)** to flash `esp32_s3_firmware` and run standard ROS 2 teleop/inspection tools alongside SSH.  
> - **Testing freshly arrived hardware?** Follow the **[Hardware Bringup Checklist](hardware-bringup-checklist.md)**.

---

## Table of Contents

- [1. Target Environment & Prerequisites](#1-target-environment--prerequisites)
- [2. Clone the Repository](#2-clone-the-repository)
- [3. Install ROS 2 Dependencies](#3-install-ros-2-dependencies)
- [4. Configure USB Serial Permissions](#4-configure-usb-serial-permissions)
- [5. Build & Flash the ESP32-S3 Firmware](#5-build--flash-the-esp32-s3-firmware)
- [6. Build the ROS 2 Workspace](#6-build-the-ros-2-workspace)
- [7. First Launch & Teleop Test](#7-first-launch--teleop-test)

---

## 1. Target Environment & Prerequisites

| Component | Expected Version / Tool |
| :--- | :--- |
| **OS** | Ubuntu 24.04 LTS |
| **ROS 2** | ROS 2 Jazzy Jalisco |
| **MCU** | ESP32-S3 (`esp32-s3-devkitc-1`, connected via native USB-CDC) |
| **Firmware Tooling** | PlatformIO Core CLI (`pio`) or VS Code PlatformIO IDE |

<br>

Make sure ROS 2 Jazzy is installed and `python3` / `colcon` are available before continuing.

---

## 2. Clone the Repository

Replace `<YOUR_GITHUB_REPO_URL>` with your fork or repository URL:

```bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws
git clone <YOUR_GITHUB_REPO_URL> IGV
cd IGV
```

> **Note:** `build/`, `install/`, `log/`, and `.pio/` are excluded via `.gitignore`, so a fresh clone contains only source, config, launch, URDF, and test files.

---

## 3. Install ROS 2 Dependencies

Install the required ROS 2 Jazzy runtime/build packages and testing tools:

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

<br>

You can also verify dependencies automatically with `rosdep` (if initialized):

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths rocker_bogie_hardware rocker_bogie_control --ignore-src -r -y
```

---

## 4. Configure USB Serial Permissions

The ESP32-S3 enumerates over native USB-CDC as `/dev/ttyACM0` (configured in `rocker_bogie_hardware/config/esp32_hardware_params.yaml`).

Add your Linux user to the `dialout` group so ROS 2 and PlatformIO can open the serial port without `sudo`:

```bash
sudo usermod -aG dialout $USER
```

> [!IMPORTANT]
> **Log out and log back in** (or reboot) for the `dialout` group membership to take effect.

<br>

After plugging in the ESP32-S3's **native USB port** (labeled `USB` / connected to GPIO 19 & 20 on DevKitC-1, not the UART bridge port), confirm the device appears:

```bash
ls -l /dev/ttyACM*
```

---

## 5. Build & Flash the ESP32-S3 Firmware

Install PlatformIO Core CLI using `pipx` (Ubuntu 24.04 blocks `pip install --user` due to PEP 668) or use the PlatformIO extension in your IDE:

```bash
sudo apt install -y pipx
pipx install platformio
pipx ensurepath
```

*(Open a new terminal after `pipx ensurepath` if `pio` isn't found immediately.)*

<br>

Build and upload the firmware to the ESP32-S3:

```bash
cd ~/ros2_ws/IGV/esp32_s3_firmware
pio run -e esp32-s3-devkitc-1 -t upload
```

<br>

### What `platformio.ini` configures automatically
- **Platform & Board:** `espressif32 @ 6.9.0`, `esp32-s3-devkitc-1`, Arduino framework
- **Native USB-CDC on Boot:** `-DARDUINO_USB_MODE=1` and `-DARDUINO_USB_CDC_ON_BOOT=1`
- **Libraries (auto-downloaded by PlatformIO):** `Adafruit BNO055`, `Adafruit Unified Sensor`, `ICM20948_WE`

> You normally only need to flash this firmware **once per ESP32-S3**. Pin mappings, PID gains, encoder signs, and IMU settings are pushed from YAML at runtime—see **[Parameters & Tuning](parameters-and-tuning.md)**.

---

## 6. Build the ROS 2 Workspace

Return to the repository root, source ROS 2 Jazzy, and build both ROS 2 packages:

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

<br>

Source the built overlay whenever you open a new terminal:

```bash
source ~/ros2_ws/IGV/install/setup.bash
```

*(Optional)* Run the unit tests right away to verify your build—see **[Conveniences, Testing & Troubleshooting](conveniences-and-testing.md#2-running-automated-tests)**.

---

## 7. First Launch & Teleop Test

> [!WARNING]
> **Lift the rover off the ground** before your first live motor test so you can safely check wheel spin direction (`motor_dir_sign`) and encoder polarity (`encoder_sign`).

### Terminal 1 — Start Hardware & Control Stack

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rocker_bogie_hardware hardware.launch.py
```

Look for a log line confirming the handshake succeeded:

```text
ESP32-S3 configured (CRC32=0x..., IMU=... @ 0x...)
ESP32-S3 drive hardware activated
```

*(If testing without an IMU connected yet, set `imu_type: "none"` in `rocker_bogie_hardware/config/esp32_hardware_params.yaml` first.)*

<br>

### Terminal 2 — Teleoperate with Keyboard

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

- Press and **hold** `i` (forward), `,` (reverse), `j` / `l` (turn), or `u` / `o` (arc turns).
- Releasing the key stops `/cmd_vel`, and the `0.5 s` watchdog automatically zeros the wheels.

<br>

### Terminal 3 — Inspect Live Feedback

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/IGV/install/setup.bash

ros2 topic list
ros2 topic echo /joint_states
ros2 topic echo /wheel_controller/commands
```

*(Note: `/odom` publishing in `controller_node.py` currently waits for steering joints in `/joint_states`, which are not yet wired in the 6-drive + IMU hardware URDF.)*

---

**Next:** Learn how the serial protocol and ROS 2 nodes talk to each other in **[Communication & Protocol](communication-protocol.md)**, or adjust pins and gains in **[Parameters & Tuning](parameters-and-tuning.md)**.
