"""
Launch 文件 — LQR 全状态控制器
用法: ros2 launch wheelchair_lqr_control lqr_control.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    pkg_share = FindPackageShare('wheelchair_lqr_control').find('wheelchair_lqr_control')
    default_config_file = os.path.join(pkg_share, 'config', 'lqr_params.yaml')

    config_file = LaunchConfiguration('config_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config_file,
            description='LQR 参数配置文件路径',
        ),
        Node(
            package='wheelchair_lqr_control',
            executable='lqr_controller',
            name='lqr_controller',
            output='screen',
            parameters=[config_file],
            remappings=[
                # 如果需要话题重映射，在这里添加，例如:
                # ('/imu/data', '/imu'),
                # ('/odom', '/wheelchair/odom'),
                # ('/cmd_torque', '/wheelchair/cmd_torque'),
            ],
        ),
    ])
