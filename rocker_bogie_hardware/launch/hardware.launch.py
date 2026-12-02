import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('rocker_bogie_description')
    hw_share = get_package_share_directory('rocker_bogie_hardware')
    ctrl_share = get_package_share_directory('rocker_bogie_control')

    default_hw_params = os.path.join(hw_share, 'config', 'esp32_hardware_params.yaml')
    default_steering_params = os.path.join(hw_share, 'config', 'st3215_steering_params.yaml')
    default_controllers = os.path.join(hw_share, 'config', 'hardware_controllers.yaml')
    default_urdf = os.path.join(desc_share, 'urdf', 'rover.urdf.xacro')

    hardware_params_arg = DeclareLaunchArgument(
        'hardware_params_file',
        default_value=default_hw_params,
        description='YAML calibration/pin file pushed to ESP32-S3 during on_configure()',
    )
    steering_params_arg = DeclareLaunchArgument(
        'steering_params_file',
        default_value=default_steering_params,
        description='YAML config file for ST3215 steering servo bus',
    )
    enable_steering_arg = DeclareLaunchArgument(
        'enable_steering',
        default_value='false',
        description='Enable 4-corner ST3215 steering ros2_control plugin and controller',
    )
    controllers_arg = DeclareLaunchArgument(
        'controllers_file',
        default_value=default_controllers,
        description='ros2_control controller manager configuration YAML',
    )
    launch_control_arg = DeclareLaunchArgument(
        'launch_control_node',
        default_value='true',
        description='Also start rocker_bogie_control (/cmd_vel -> /wheel_controller/commands)',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock (false for real ESP32-S3 hardware)',
    )
    publish_odom_tf_arg = DeclareLaunchArgument(
        'publish_odom_tf',
        default_value='true',
        description='Have rocker_bogie_control publish odom -> base_footprint TF (set false when using EKF)',
    )

    robot_description = ParameterValue(
        Command([
            'xacro ',
            default_urdf,
            ' config_file:=',
            LaunchConfiguration('hardware_params_file'),
            ' steering_config_file:=',
            LaunchConfiguration('steering_params_file'),
            ' enable_steering:=',
            LaunchConfiguration('enable_steering'),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[LaunchConfiguration('controllers_file')],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    wheel_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['wheel_controller', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    steering_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['steering_controller', '--controller-manager', '/controller_manager'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_steering')),
    )

    imu_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['imu_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen',
    )

    rocker_bogie_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ctrl_share, 'launch', 'control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'publish_tf': LaunchConfiguration('publish_odom_tf'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_control_node')),
    )

    return LaunchDescription([
        hardware_params_arg,
        steering_params_arg,
        enable_steering_arg,
        controllers_arg,
        launch_control_arg,
        use_sim_time_arg,
        publish_odom_tf_arg,
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        wheel_controller_spawner,
        steering_controller_spawner,
        imu_broadcaster_spawner,
        rocker_bogie_control_launch,
    ])
