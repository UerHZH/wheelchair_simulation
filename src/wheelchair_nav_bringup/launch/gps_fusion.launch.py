from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )
    declare_params_file = DeclareLaunchArgument(
        'params_file',
        description='Full path to robot_localization params',
    )

    ekf_filter_odom = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('odometry/filtered', '/odometry/local'),
        ],
    )

    gps_map_odom_bridge = Node(
        package='wheelchair_nav_bringup',
        executable='gps_map_odom_bridge',
        name='gps_map_odom_bridge',
        output='screen',
        parameters=[{
            'gps_topic': '/gps/fix',
            'imu_topic': '/imu/data',
            'output_topic': '/gps/odometry',
            'frame_id': 'map',
            'child_frame_id': 'base_link',
            'publish_hz': 10.0,
            'use_imu_yaw': True,
            'position_convention': 'enu',
            'yaw_convention': 'enu',
            'swap_xy': False,
            # Keep map frame aligned with Gazebo world axes by default.
            'x_sign': 1.0,
            'y_sign': 1.0,
            'yaw_sign': 1.0,
            'yaw_offset_deg': 0.0,
            'covariance_xy': 0.30,
            'covariance_yaw': 0.40,
            'covariance_v': 0.80,
        }, {'use_sim_time': use_sim_time}],
    )

    ekf_filter_map = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        parameters=[params_file, {'use_sim_time': use_sim_time}],
        remappings=[
            ('odometry/filtered', '/odometry/global'),
        ],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_params_file,
        ekf_filter_odom,
        gps_map_odom_bridge,
        ekf_filter_map,
    ])
