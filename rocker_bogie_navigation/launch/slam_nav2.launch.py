import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory('rocker_bogie_description')
    nav_share = get_package_share_directory('rocker_bogie_navigation')
    nav2_share = get_package_share_directory('nav2_bringup')

    default_urdf = os.path.join(desc_share, 'urdf', 'rover.urdf.xacro')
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
    use_visual_odom_arg = DeclareLaunchArgument(
        'use_visual_odom',
        default_value='false',
        description='Use D435i rgbd_odometry + robot_state_publisher (handheld without wheel /odom)',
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
    use_visual_odom = LaunchConfiguration('use_visual_odom')

    robot_description = ParameterValue(
        Command(['xacro ', default_urdf]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        condition=IfCondition(use_visual_odom),
    )

    sensors_ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'sensors_ekf.launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'launch_camera': LaunchConfiguration('launch_camera'),
            'launch_ekf': PythonExpression([
                "'false' if '", use_visual_odom, "' == 'true' else 'true'"
            ]),
        }.items(),
    )

    rgbd_odom_node = Node(
        package='rtabmap_odom',
        executable='rgbd_odometry',
        name='rgbd_odometry',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'approx_sync': True,
            'approx_sync_max_interval': 0.05,
            'wait_imu_to_init': False,
            'Odom/ImageDecimation': '2',
            'Vis/MaxFeatures': '400',
            'OdomF2M/MaxSize': '1000',
            'Odom/ResetCountdown': '1',
            'Odom/GuessMotion': 'true',
        }],
        remappings=[
            ('rgb/image', '/camera/camera/color/image_raw'),
            ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
            ('rgb/camera_info', '/camera/camera/color/camera_info'),
            ('imu', '/imu/data'),
            ('odom', '/odom'),
        ],
        condition=IfCondition(use_visual_odom),
    )

    rtabmap_ekf_node = Node(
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
        condition=UnlessCondition(use_visual_odom),
    )

    rtabmap_visual_node = Node(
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
            ('odom', '/odom'),
            ('map', '/map'),
        ],
        arguments=['-d'],
        condition=IfCondition(use_visual_odom),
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

    trajectory_ekf_node = Node(
        package='rocker_bogie_navigation',
        executable='odom_to_path.py',
        name='odom_to_path',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('odom', '/odometry/filtered')],
        condition=UnlessCondition(use_visual_odom),
    )

    trajectory_visual_node = Node(
        package='rocker_bogie_navigation',
        executable='odom_to_path.py',
        name='odom_to_path',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('odom', '/odom')],
        condition=IfCondition(use_visual_odom),
    )

    return LaunchDescription([
        use_sim_time_arg,
        launch_camera_arg,
        launch_nav2_arg,
        use_visual_odom_arg,
        rtabmap_params_arg,
        nav2_params_arg,
        robot_state_publisher,
        sensors_ekf_launch,
        rgbd_odom_node,
        rtabmap_ekf_node,
        rtabmap_visual_node,
        trajectory_ekf_node,
        trajectory_visual_node,
        nav2_launch,
    ])
