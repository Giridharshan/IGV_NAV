# `rocker_bogie_control`

ROS 2 Jazzy (`ament_python`) kinematics, steering-alignment guard, and wheel odometry controller for 6-drive / 4-steer rocker-bogie rovers.

> **Main Docs:** [Repository Home](../README.md) · [New-Device Setup](../docs/setup-new-device.md) · [Communication Protocol](../docs/communication-protocol.md) · [Parameters & Tuning](../docs/parameters-and-tuning.md)

---

## What It Provides

- **4 Kinematic Modes (`kinematics.py`):**
  - `stop` — holds last steering angles (or centers if `center_steering_on_stop: true`) when below deadbands
  - `straight` — equal angular speeds on all 6 wheels, `0.0 rad` steering
  - `ackermann` — per-wheel Ackermann turning radii & speeds scaled so even the outermost wheel stays within `max_wheel_angular_vel`
  - `point_turn` — in-place rotation when `linear.x` is within deadband and `angular.z` is non-zero
- **Steering Alignment Guard:** scales or holds wheel drive speeds when measured steering angles trail target angles
- **Proportional Acceleration Slew Limiter (`max_wheel_accel`):** limits acceleration while preserving left/right wheel speed ratios
- **6-Wheel Least-Squares RK2 Odometry:** estimates body `(linear_x, angular_z)` from `/joint_states`, integrates `(x, y, yaw)`, and publishes `/odom` + `odom -> base_footprint` TF
- **Watchdog Safety:** zeros wheel commands if `/cmd_vel` stops arriving for longer than `cmd_vel_timeout` (`0.5 s`)

---

## ROS 2 Interfaces

| Direction | Topic (Default) | Message Type | Notes |
| :--- | :--- | :--- | :--- |
| **Sub** | `/cmd_vel` | `Twist` (or `TwistStamped` if `use_stamped_vel: true`) | Input body velocity command |
| **Sub** | `/joint_states` | `sensor_msgs/msg/JointState` | Wheel velocities + steering positions (if present) |
| **Pub** | `/wheel_controller/commands` | `std_msgs/msg/Float64MultiArray` | `[FL, ML, RL, FR, MR, RR]` wheel velocities `[rad/s]` |
| **Pub** | `/steering_controller/commands` | `std_msgs/msg/Float64MultiArray` | `[FL, RL, FR, RR]` steering angles `[rad]` |
| **Pub** | `/odom` (+ TF) | `nav_msgs/msg/Odometry` | Published at `/joint_states` rate when `enable_odometry: true` |

---

## Package Layout

| Path | Purpose |
| :--- | :--- |
| `rocker_bogie_control/kinematics.py` | Pure ROS-agnostic kinematics, steering guard, rate limiter, and RK2 odometry math |
| `rocker_bogie_control/controller_node.py` | `RockerBogieControllerNode` (`rocker_bogie_controller` executable) |
| `config/rover_params.yaml` | Rover dimensions, topic names, direction signs, guard tolerances, and odometry config |
| `config/controllers.yaml` | Full 6-wheel + 4-steering `ros2_control` controller configuration |
| `launch/control.launch.py` | Launches `rocker_bogie_controller` with overridable arguments |
| `resource/rocker_bogie_control` | ROS 2 `ament_index` package registration marker for `ament_python` |
| `test/test_kinematics.py` & `test/test_controller_node.py` | Unit tests for math and ROS 2 node pub/sub behavior |

---

## Usage

Note that `control.launch.py` defaults `use_sim_time` to `true` (for Gazebo simulation). When running without a simulation `/clock`, pass `use_sim_time:=false`:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch rocker_bogie_control control.launch.py use_sim_time:=false
```

*(When using real hardware, `rocker_bogie_hardware/launch/hardware.launch.py` already includes `control.launch.py` with `use_sim_time:=false`.)*

---

## Running Tests

```bash
cd rocker_bogie_control
source /opt/ros/jazzy/setup.bash
pytest
```
