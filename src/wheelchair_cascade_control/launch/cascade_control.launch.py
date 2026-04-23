#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    pkg_share = FindPackageShare('wheelchair_cascade_control').find('wheelchair_cascade_control')
    default_config = os.path.join(pkg_share, 'config', 'cascade_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Cascade controller config yaml path',
        ),
        Node(
            package='wheelchair_cascade_control',
            executable='cascade_controller',
            name='cascade_controller',
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {'use_sim_time': True},
            ],
        ),
    ])
