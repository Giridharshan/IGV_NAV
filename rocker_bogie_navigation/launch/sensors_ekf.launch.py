import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory('rocker_bogie_navigation')
    default_realsense = os.path.join(nav_share, 'config', 'realsense_d435i.yaml')
    default_ekf = os.path.join(nav_share, 'config', 'ekf.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock',
    )
    launch_camera_arg = DeclareLaunchArgument(
        'launch_camera',
        default_value='true',
        description='Start RealSense D435i driver (set false in simulation)',
    )
    launch_ekf_arg = DeclareLaunchArgument(
        'launch_ekf',
        default_value='true',
        description='Start robot_localization EKF node',
    )
    realsense_params_arg = DeclareLaunchArgument(
        'realsense_params_file',
        default_value=default_realsense,
        description='RealSense D435i YAML parameters',
    )
    ekf_params_arg = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=default_ekf,
        description='robot_localization EKF YAML parameters',
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    realsense_node = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace='camera',
        name='camera',
        output='screen',
        parameters=[
            LaunchConfiguration('realsense_params_file'),
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('launch_camera')),
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'use_mag': False,
            'publish_tf': False,
            'world_frame': 'enu',
            'stateless': False,
        }],
        remappings=[
            ('imu/data_raw', '/camera/camera/imu'),
            ('imu/data', '/imu/data'),
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            LaunchConfiguration('ekf_params_file'),
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration('launch_ekf')),
    )

    return LaunchDescription([
        use_sim_time_arg,
        launch_camera_arg,
        launch_ekf_arg,
        realsense_params_arg,
        ekf_params_arg,
        realsense_node,
        imu_filter_node,
        ekf_node,
    ])
