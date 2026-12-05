# Setup on a Raspberry Pi (ROS 2 Only — No ESP32 Firmware)

Use this guide for the standard **two-device workflow**:
- **Laptop / PC:** Follows **[Setup on a Laptop](setup-laptop.md)** to compile & flash `esp32_s3_firmware` once with PlatformIO, then connects over SSH + Wi-Fi for teleop and live RPM / PID tuning.
- **Raspberry Pi:** Runs the **entire ROS 2 + navigation stack** (`rocker_bogie_hardware`, `rocker_bogie_control`, Nav2/SLAM) connected to the pre-flashed ESP32-S3 over USB-CDC—**no PlatformIO or `esp32_s3_firmware/` needed on the Pi**.

Using Git **sparse checkout**, the Pi downloads and checks out **only** `rocker_bogie_hardware/` and `rocker_bogie_control/`.

---

## Table of Contents

- [1. Prerequisites](#1-prerequisites)
- [2. Sparse-Clone Without the ESP32 Firmware](#2-sparse-clone-without-the-esp32-firmware)
- [3. Install ROS 2 Dependencies (No PlatformIO Needed)](#3-install-ros-2-dependencies-no-platformio-needed)
- [4. Configure USB Serial Permissions](#4-configure-usb-serial-permissions)
- [5. Build & Launch on the Pi](#5-build--launch-on-the-pi)
- [6. Remote Teleop & Topic Checks from Your Laptop](#6-remote-teleop--topic-checks-from-your-laptop)
- [7. Updating Later (or Restoring Full Repo)](#7-updating-later-or-restoring-full-repo)

---

## 1. Prerequisites

| Component | Expected Setup |
| :--- | :--- |
| **OS** | Ubuntu 24.04 Server / Desktop (64-bit) on Raspberry Pi |
| **ROS 2** | ROS 2 Jazzy Jalisco |
| **ESP32-S3** | Already flashed once from your PC (`esp32_s3_firmware`) |
| **Git** | `git >= 2.27` (Ubuntu 24.04 ships Git 2.43) |

---

## 2. Sparse-Clone Without the ESP32 Firmware

Replace `<YOUR_GITHUB_REPO_URL>` with your fork or repository URL:

```bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws

git clone --filter=blob:none --sparse <YOUR_GITHUB_REPO_URL> IGV
cd IGV
git sparse-checkout set rocker_bogie_hardware rocker_bogie_control
```

<br>

Verify what is checked out:

```bash
ls -la
```

You should see only `.git/`, `.gitignore`, `README.md`, `rocker_bogie_control/`, and `rocker_bogie_hardware/`—**`esp32_s3_firmware/` is not cloned**.

---

## 3. Install ROS 2 Dependencies (No PlatformIO Needed)

Install only the ROS 2 build and runtime dependencies:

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
  ros-jazzy-xacro
```

*(Optional: add `ros-jazzy-teleop-twist-keyboard` if you want to run keyboard teleop directly via SSH on the Pi instead of from your laptop.)*

---

## 4. Configure USB Serial Permissions

Allow your Pi user to open `/dev/ttyACM0` without `sudo`:

```bash
sudo usermod -aG dialout $USER
```

> [!IMPORTANT]
> **Log out and log back in** (or reboot the Pi) so the `dialout` group takes effect.

<br>

Plug the ESP32-S3's **native USB-CDC port** into the Raspberry Pi USB port and verify it shows up:

```bash
ls -l /dev/ttyACM*
```

*(If it enumerates as `/dev/ttyACM1` instead of `/dev/ttyACM0`, update `serial_port` in `rocker_bogie_hardware/config/esp32_hardware_params.yaml`.)*

---

## 5. Build & Launch on the Pi

Build both ROS 2 packages:

```bash
cd ~/ros2_ws/IGV
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

<br>

Start the rover hardware & controller stack:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/IGV/install/setup.bash
ros2 launch rocker_bogie_hardware hardware.launch.py
```

When the handshake completes, you will see:

```text
ESP32-S3 configured (CRC32=0x..., IMU=... @ 0x...)
ESP32-S3 drive hardware activated
```

> **Changing Pins / PID / IMU on the Pi:** Even without `esp32_s3_firmware` cloned on the Pi, you can still tune pins, `ticks_per_rev`, signs, PID gains, and IMU settings in `rocker_bogie_hardware/config/esp32_hardware_params.yaml`—they are pushed to the ESP32-S3 automatically on every launch.

---

## 6. Remote Teleop & Topic Checks from Your Laptop

When the Raspberry Pi and your laptop are on the **same Wi-Fi / LAN** and share the same `ROS_DOMAIN_ID`:

- **On Raspberry Pi (in SSH):** keep `ros2 launch rocker_bogie_hardware hardware.launch.py` running.
- **On your laptop:** run standard keyboard teleop or inspect live topics:
  ```bash
  source /opt/ros/jazzy/setup.bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ```

See **[Setup on a Laptop](setup-laptop.md#5-side-by-side-ssh--teleop--topic-inspection)** and **[Hardware Bringup Checklist](hardware-bringup-checklist.md)** for full verification steps.

---

## 7. Updating Later (or Restoring Full Repo)

### Pull Latest ROS 2 Code (Keeps ESP32 Excluded)

```bash
cd ~/ros2_ws/IGV
git pull
colcon build --symlink-install
```

<br>

### Need `esp32_s3_firmware/` Later?

You can add it or restore all folders anytime without re-cloning:

```bash
# Add firmware folder while staying sparse
git sparse-checkout add esp32_s3_firmware

# Or check out the entire repository
git sparse-checkout disable
```

---

## 8. Shared Pi Git Workflow (Team Dev)

Since multiple devs share the `rover` user on `igvpi`, do not store personal GitHub tokens or SSH keys globally on the Pi.

- `origin` (`rignitc/IGV_NAV`) uses a repo-only SSH deploy key (`~/.ssh/igv_nav_deploy` via `Host github-igv-nav` in `~/.ssh/config`). `upstream` points to `Giridharshan/IGV_NAV`.
- Repo-local `user.name` / `user.email` is set to `igvpi` as a fallback. When you commit your own changes, pass `--author`:
  ```bash
  git add -A
  git commit --author="Your Name <you@example.com>" -m "short summary of change"
  git push -u origin <your-branch>
  ```
- Work on a short feature branch per task (e.g. `cleanup-urdf-joints`, `st3215-steering`), test locally, then open a PR into `rignitc/IGV_NAV:main` (and sync from `upstream` with `git fetch upstream`).
