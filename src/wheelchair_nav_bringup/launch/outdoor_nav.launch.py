import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('wheelchair_nav_bringup')
    sim_share = get_package_share_directory('wheelchair_gazebo_sim')

    default_world = os.path.join(sim_share, 'worlds', 'baylands_world.sdf')
    default_ekf_params = os.path.join(bringup_share, 'config', 'ekf_outdoor.yaml')
    default_nav2_params = os.path.join(bringup_share, 'config', 'nav2_outdoor_params.yaml')
    default_rviz_config = os.path.join(bringup_share, 'rviz', 'nav_outdoor.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world_file = LaunchConfiguration('world_file')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    gazebo_master_uri = LaunchConfiguration('gazebo_master_uri')
    nav_rviz = LaunchConfiguration('nav_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config')
    ekf_params_file = LaunchConfiguration('ekf_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'model_variant': 'nav',
            'run_lqr': 'false',
            'run_cascade': 'false',
            'run_rviz': 'false',
            'gazebo_gui': gazebo_gui,
            'world_file': world_file,
            'gazebo_master_uri': gazebo_master_uri,
            'use_ekf_odom': 'true',
            'ros_localhost_only': '1',
            'rmw_implementation': 'rmw_fastrtps_cpp',
        }.items(),
    )

    gps_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'gps_fusion_outdoor.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': ekf_params_file,
        }.items(),
    )

    navigation_launch = TimerAction(
        period=10.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'navigation.launch.py')
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params_file,
            }.items(),
        )],
    )

    rviz = TimerAction(
        period=2.0,
        actions=[Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config_file],
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(nav_rviz),
        )],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world_file', default_value=default_world),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('gazebo_master_uri', default_value='http://127.0.0.1:11345'),
        DeclareLaunchArgument('nav_rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz_config),
        DeclareLaunchArgument('ekf_params_file', default_value=default_ekf_params),
        DeclareLaunchArgument('nav2_params_file', default_value=default_nav2_params),
        sim_launch,
        gps_fusion_launch,
        navigation_launch,
        rviz,
    ])
