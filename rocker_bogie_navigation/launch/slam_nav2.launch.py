import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory('rocker_bogie_navigation')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_rtabmap = os.path.join(nav_share, 'config', 'rtabmap.yaml')
    default_nav2 = os.path.join(nav_share, 'config', 'nav2_params.yaml')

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
    launch_nav2_arg = DeclareLaunchArgument(
        'launch_nav2',
        default_value='true',
        description='Start Nav2 stack alongside RTAB-Map',
    )
    rtabmap_params_arg = DeclareLaunchArgument(
        'rtabmap_params_file',
        default_value=default_rtabmap,
        description='RTAB-Map SLAM YAML parameters',
    )
    nav2_params_arg = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=default_nav2,
        description='Nav2 YAML parameters',
    )

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    sensors_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'sensors_ekf.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'launch_camera': LaunchConfiguration('launch_camera'),
        }.items(),
    )

    rtabmap_node = Node(
        package='rtabmap_slam',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[
            LaunchConfiguration('rtabmap_params_file'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('rgb/image', '/camera/camera/color/image_raw'),
            ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
            ('rgb/camera_info', '/camera/camera/color/camera_info'),
            ('odom', '/odometry/filtered'),
            ('map', '/map'),
        ],
        arguments=['-d'],
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'params_file': LaunchConfiguration('nav2_params_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('launch_nav2')),
    )

    return LaunchDescription([
        use_sim_time_arg,
        launch_camera_arg,
        launch_nav2_arg,
        rtabmap_params_arg,
        nav2_params_arg,
        sensors_ekf_launch,
        rtabmap_node,
        nav2_launch,
    ])
