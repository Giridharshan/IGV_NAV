# `rocker_bogie_navigation`

Perception, 3D EKF sensor fusion, RTAB-Map RGB-D SLAM, and outdoor Nav2 configs for the rocker-bogie rover.

## Launches

- **`sensors_ekf.launch.py`**  
  Starts the RealSense D435i (`realsense2_camera_node`), `imu_filter_madgwick` (`/camera/camera/imu` -> `/imu/data`), and `robot_localization` 3D EKF (`ekf_node`, fusing `/odom` + `/imu/data` into `/odometry/filtered`).
  - `launch_camera:=false` for simulation
  - `launch_ekf:=false` when running visual odometry only

- **`slam_nav2.launch.py`**  
  Runs `sensors_ekf.launch.py` + RTAB-Map RGB-D SLAM (`/map`, `/cloud_map`) + `odom_to_path.py` (`/trajectory`) + Nav2 (`SmacPlannerHybrid` + `MPPIController` + 3D `VoxelLayer`).
  - `use_visual_odom:=true` — handheld D435i mode using `rgbd_odometry` + `robot_state_publisher` (no wheel `/odom` needed)
  - `launch_nav2:=false` — SLAM/mapping only

## Helper Scripts

- `ros2 run rocker_bogie_navigation odom_to_path.py` — publishes `nav_msgs/Path` on `/trajectory` for RViz/Foxglove.
- `ros2 run rocker_bogie_navigation eval_odom.py` — prints `/odom` Hz, lost frames, path length, and return-to-start closure error.
