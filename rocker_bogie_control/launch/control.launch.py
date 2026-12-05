import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('rocker_bogie_control')
    default_params_file = os.path.join(pkg_share, 'config', 'rover_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params_file,
            description='Path to YAML parameter file for rocker_bogie_controller',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use Gazebo /clock simulation time',
        ),
        DeclareLaunchArgument(
            'cmd_vel_topic',
            default_value='/cmd_vel',
            description='Input velocity command topic',
        ),
        DeclareLaunchArgument(
            'use_stamped_vel',
            default_value='false',
            description='Subscribe to geometry_msgs/TwistStamped instead of Twist',
        ),
        DeclareLaunchArgument(
            'publish_tf',
            default_value='true',
            description='Publish odom -> base_footprint TF (set false when running EKF)',
        ),
        Node(
            package='rocker_bogie_control',
            executable='rocker_bogie_controller',
            name='rocker_bogie_controller',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'use_sim_time': ParameterValue(
                        LaunchConfiguration('use_sim_time'), value_type=bool
                    ),
                    'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
                    'use_stamped_vel': ParameterValue(
                        LaunchConfiguration('use_stamped_vel'), value_type=bool
                    ),
                    'publish_tf': ParameterValue(
                        LaunchConfiguration('publish_tf'), value_type=bool
                    ),
                },
            ],
        ),
    ])
