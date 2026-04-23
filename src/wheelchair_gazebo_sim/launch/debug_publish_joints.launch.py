#!/usr/bin/env python3
"""
临时 launch：启动 `robot_state_publisher` 并发布轮子零位姿 TF，用于调试 TF/URDF。

用法示例（在工作空间已构建并 source 后）：
  ros2 launch wheelchair_gazebo_sim debug_publish_joints.launch.py
"""

import os
from xml.dom import Node as DomNode

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def _strip_xml_comments(node):
    removable = []
    for child in node.childNodes:
        if child.nodeType == DomNode.COMMENT_NODE:
            removable.append(child)
        else:
            _strip_xml_comments(child)
    for child in removable:
        node.removeChild(child)
        child.unlink()


def _robot_description_xml(xacro_file: str, controllers_file: str) -> str:
    doc = xacro.process_file(
        xacro_file,
        mappings={
            'controllers_file': controllers_file,
            'simple_visuals': 'false',
        }
    )
    _strip_xml_comments(doc)
    return doc.documentElement.toxml()


def generate_launch_description():
    pkg_share = get_package_share_directory('wheelchair_gazebo_sim')
    xacro_file = os.path.join(pkg_share, 'urdf', 'wheelchair.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'wheelchair.rviz')

    robot_description = _robot_description_xml(xacro_file, controllers_file)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )

    odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_link'],
        output='screen',
    )

    left_wheel_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0.25', '-0.30', '0', '0', '0', 'base_link', 'left_wheel_link'],
        output='screen',
    )

    right_wheel_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '-0.25', '-0.30', '0', '0', '0', 'base_link', 'right_wheel_link'],
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        odom_tf,
        left_wheel_tf,
        right_wheel_tf,
        rviz2,
    ])
