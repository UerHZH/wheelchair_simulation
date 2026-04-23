#!/usr/bin/env python3
"""
最小化 Gazebo GUI 排查 launch。

用途：
  1. 只启动 gzserver/gzclient + robot_state_publisher + RViz2
  2. 通过 xacro 参数逐步裁剪 visual / sensor
  3. 用于定位哪个组件会触发 gzclient 的 Ogre 崩溃
"""

import os
from pathlib import Path
from xml.dom import Node as DomNode

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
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


def _robot_description_xml(xacro_file: str, mappings: dict[str, str]) -> str:
    doc = xacro.process_file(xacro_file, mappings=mappings)
    _strip_xml_comments(doc)
    return doc.documentElement.toxml()


def _bool_str(value: str) -> str:
    return 'true' if str(value).lower() in ('1', 'true', 'yes', 'on') else 'false'


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('wheelchair_gazebo_sim')
    xacro_file = os.path.join(pkg_share, 'urdf', 'wheelchair.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    default_world = os.path.join(pkg_share, 'worlds', 'wheelchair_world.sdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'wheelchair.rviz')
    gzclient_home = '/tmp/wheelchair_gazebo_gui_home'
    gazebo_spawn_urdf = '/tmp/wheelchair_gazebo_bisect.urdf'
    os.makedirs(os.path.join(gzclient_home, '.gazebo'), exist_ok=True)

    simple_visuals = _bool_str(LaunchConfiguration('simple_visuals').perform(context))
    enable_decorations = _bool_str(LaunchConfiguration('enable_decorations').perform(context))
    enable_wheel_visuals = _bool_str(LaunchConfiguration('enable_wheel_visuals').perform(context))
    enable_imu_visual = _bool_str(LaunchConfiguration('enable_imu_visual').perform(context))
    enable_imu_sensor = _bool_str(LaunchConfiguration('enable_imu_sensor').perform(context))
    enable_imu_link = 'true' if (
        enable_imu_visual == 'true' or enable_imu_sensor == 'true'
    ) else 'false'
    enable_wheels = _bool_str(LaunchConfiguration('enable_wheels').perform(context))
    enable_ros2_control = _bool_str(LaunchConfiguration('enable_ros2_control').perform(context))
    enable_gazebo_materials = _bool_str(
        LaunchConfiguration('enable_gazebo_materials').perform(context)
    )
    gazebo_gui = _bool_str(LaunchConfiguration('gazebo_gui').perform(context))
    gazebo_software_rendering = _bool_str(
        LaunchConfiguration('gazebo_software_rendering').perform(context)
    )
    world_file = LaunchConfiguration('world_file').perform(context) or default_world

    mappings = {
        'controllers_file': controllers_file,
        'simple_visuals': simple_visuals,
        'enable_decorations': enable_decorations,
        'enable_wheel_visuals': enable_wheel_visuals,
        'enable_imu_visual': enable_imu_visual,
        'enable_imu_sensor': enable_imu_sensor,
        'enable_imu_link': enable_imu_link,
        'enable_wheels': enable_wheels,
        'enable_ros2_control': enable_ros2_control,
        'enable_gazebo_materials': enable_gazebo_materials,
    }
    robot_description = _robot_description_xml(xacro_file, mappings)
    Path(gazebo_spawn_urdf).write_text(robot_description, encoding='utf-8')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch', 'gzserver.launch.py',
            ])
        ]),
        launch_arguments={
            'pause': 'true',
            'world': world_file,
            'verbose': 'false',
        }.items(),
    )

    actions = [
        gzserver,
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
        ),
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=[
                '-file', gazebo_spawn_urdf,
                '-entity', 'wheelchair_bisect',
                '-timeout', '120.0',
                '-x', '0', '-y', '0', '-z', '0.45',
            ],
        ),
        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    arguments=['-d', rviz_config],
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                )
            ],
        ),
    ]

    if gazebo_gui == 'true':
        client_env = {'HOME': gzclient_home}
        if gazebo_software_rendering == 'true':
            client_env.update({
                'LIBGL_ALWAYS_SOFTWARE': '1',
                'QT_XCB_GL_INTEGRATION': 'none',
            })
        actions.append(
            TimerAction(
                period=2.0,
                actions=[
                    ExecuteProcess(
                        cmd=['gzclient'],
                        output='screen',
                        additional_env=client_env,
                    )
                ],
            )
        )

    if enable_wheels == 'true':
        actions.append(
            Node(
                package='wheelchair_gazebo_sim',
                executable='publish_joint_states',
                output='screen',
                parameters=[{'rate': 20.0, 'use_sim_time': True}],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world_file', default_value=''),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('gazebo_software_rendering', default_value='true'),
        DeclareLaunchArgument('simple_visuals', default_value='false'),
        DeclareLaunchArgument('enable_decorations', default_value='true'),
        DeclareLaunchArgument('enable_wheel_visuals', default_value='true'),
        DeclareLaunchArgument('enable_imu_visual', default_value='true'),
        DeclareLaunchArgument('enable_imu_sensor', default_value='true'),
        DeclareLaunchArgument('enable_wheels', default_value='true'),
        DeclareLaunchArgument('enable_ros2_control', default_value='true'),
        DeclareLaunchArgument('enable_gazebo_materials', default_value='true'),
        OpaqueFunction(function=_launch_setup),
    ])
