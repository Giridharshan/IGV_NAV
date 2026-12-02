# Setup on a Laptop (ESP32 Flashing + SSH & ROS 2 Tools)

Use this guide to set up your **laptop / workstation** for the two-device rover workflow:

1. **Flash the ESP32-S3** over USB using PlatformIO (`esp32_s3_firmware`).
2. **SSH into the Raspberry Pi** to launch the rover (`rocker_bogie_hardware` + navigation).
3. **Run teleop and inspect live topics over Wi-Fi** using standard ROS 2 tools (`teleop_twist_keyboard`, `ros2 topic echo`, `ros2 topic hz`, `rqt_plot`).

---

## Table of Contents

- [1. Prerequisites](#1-prerequisites)
- [2. Sparse-Clone Firmware Only (Laptop)](#2-sparse-clone-firmware-only-laptop)
- [3. Flash the ESP32-S3 Firmware (PlatformIO)](#3-flash-the-esp32-s3-firmware-platformio)
- [4. Optional: Standard ROS 2 Tools Over Wi-Fi (`ROS_DOMAIN_ID`)](#4-optional-standard-ros-2-tools-over-wi-fi-ros_domain_id)
- [5. Side-by-Side SSH + Teleop / Topic Inspection](#5-side-by-side-ssh--teleop--topic-inspection)

---

## 1. Prerequisites

| Tool | Purpose on Laptop |
| :--- | :--- |
| **PlatformIO CLI (`pio`)** or VS Code PlatformIO | Compile & flash `esp32_s3_firmware` over USB |
| **Ubuntu 24.04 + ROS 2 Jazzy** *(optional)* | Run `teleop_twist_keyboard`, `ros2 topic echo`, or `rqt_plot` over Wi-Fi |

---

## 2. Sparse-Clone Firmware Only (Laptop)

If your laptop only needs to build and flash the ESP32-S3 firmware:

```bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws

git clone --filter=blob:none --sparse <YOUR_GITHUB_REPO_URL> IGV
cd IGV
git sparse-checkout set esp32_s3_firmware
```

*(If you also want to browse or build `rocker_bogie_control` locally, include it too: `git sparse-checkout set esp32_s3_firmware rocker_bogie_control`.)*

---

## 3. Flash the ESP32-S3 Firmware (PlatformIO)

1. Install PlatformIO via `pipx` (Ubuntu 24.04 blocks `pip install --user` due to PEP 668) or use the PlatformIO IDE extension, and allow USB serial access:
   ```bash
   sudo apt install -y pipx
   pipx install platformio
   pipx ensurepath
   sudo usermod -aG dialout $USER
   ```
   *(Log out and log back in after `dialout` / `pipx ensurepath`.)*

2. Plug the ESP32-S3 into your laptop's **native USB-CDC port** (GPIO 19/20 on DevKitC-1, not the UART bridge port) and flash:
   ```bash
   cd ~/ros2_ws/IGV/esp32_s3_firmware
   pio run -e esp32-s3-devkitc-1 -t upload
   ```

3. Move the USB cable to the **Raspberry Pi**—you do not need PlatformIO on the Pi.

---

## 4. Optional: Standard ROS 2 Tools Over Wi-Fi (`ROS_DOMAIN_ID`)

If ROS 2 Jazzy is installed on your laptop, install the standard teleop/plot packages (no workspace build required):

```bash
sudo apt update
sudo apt install -y ros-jazzy-teleop-twist-keyboard ros-jazzy-rqt-plot
```

<br>

Set the same `ROS_DOMAIN_ID` on **both** the Raspberry Pi and your laptop (for example, in `~/.bashrc`):

```bash
export ROS_DOMAIN_ID=42
```

*(Make sure both machines are on the same LAN/Wi-Fi subnet and any firewall allows ROS 2 DDS traffic.)*

---

## 5. Side-by-Side SSH + Teleop / Topic Inspection

### Terminal 1 — SSH to Raspberry Pi (Launch Stack & Edit Parameters)

```bash
ssh <PI_USER>@<PI_IP>
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rocker_bogie_hardware hardware.launch.py
```

<br>

### Terminal 2 — Laptop: Keyboard Teleop Over Wi-Fi

```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

*(Hold the movement key down while driving—`rocker_bogie_controller` stops the wheels if `/cmd_vel` goes silent for more than `0.5 s`.)*

<br>

### Terminal 3 — Laptop: Inspect Live Feedback (`rad/s`, `/joint_states`, `rqt_plot`)

```bash
source /opt/ros/jazzy/setup.bash

ros2 topic list
ros2 topic hz /joint_states
ros2 topic echo /joint_states
ros2 topic echo /wheel_controller/commands
```

You can also plot commanded vs. measured wheel angular velocity (`rad/s`) directly with `rqt_plot` (check `ros2 topic echo /joint_states` `name` order so the `velocity[i]` index matches `data[0]`):

```bash
ros2 run rqt_plot rqt_plot \
  /wheel_controller/commands/data[0] \
  /joint_states/velocity[0]
```

> **When components arrive:** Follow **[Hardware Bringup & Verification Checklist](hardware-bringup-checklist.md)** step by step.
