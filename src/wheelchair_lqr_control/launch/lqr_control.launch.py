"""
Launch 文件 — LQR 全状态控制器
用法: ros2 launch wheelchair_lqr_control lqr_control.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, FindExecutable, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    pkg_share = FindPackageShare('wheelchair_lqr_control').find('wheelchair_lqr_control')
    config_file = os.path.join(pkg_share, 'config', 'lqr_params.yaml')

    return LaunchDescription([
        # 参数文件路径
        DeclareLaunchArgument(
            'config_file',
            default_value=config_file,
            description='LQR 参数配置文件路径',
        ),

        # LQR 控制器节点
        Node(
            package='wheelchair_lqr_control',
            executable='lqr_controller',
            name='lqr_controller',
            output='screen',
            parameters=[{
                'physical.M': 60.0,
                'physical.m': 2.0,
                'physical.R': 0.15,
                'physical.L': 0.3,
                'physical.g': 9.8,
                'physical.J_pitch': 5.4,
                'physical.J_yaw': 8.0,
                'physical.beta_pitch': 0.01,
                'physical.beta_yaw': 0.05,
                'physical.d': 0.5,
                'lqr.Q': [2000.0, 500.0, 100000.0, 1000.0, 100.0, 100.0],
                'lqr.R': [2.0, 2.0],
                'limits.torque_max': 50.0,
                'limits.velocity_max': 1.0,
                'control.rate': 100.0,
                'target.position': 0.0,
                'target.yaw': 0.0,
            }],
            remappings=[
                # 如果需要话题重映射，在这里添加，例如:
                # ('/imu/data', '/imu'),
                # ('/odom', '/wheelchair/odom'),
                # ('/cmd_torque', '/wheelchair/cmd_torque'),
            ],
        ),
    ])
