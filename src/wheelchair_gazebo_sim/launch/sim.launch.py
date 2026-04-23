#!/usr/bin/env python3
"""
仿真启动文件 — Gazebo 使用原生 SDF，RViz2 使用 URDF。

这样保留了 `robot_state_publisher` + RViz 的正常 TF/模型显示路径，
同时绕过了当前机器上 `spawn_entity.py` 动态插入 URDF 后触发的 gzclient 崩溃路径。
"""

import os
from pathlib import Path
import xml.etree.ElementTree as ET
from xml.dom import Node as DomNode

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch.conditions
import xacro


def _has_library(lib_name: str) -> bool:
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if prefix and os.path.exists(os.path.join(prefix, 'lib', lib_name)):
            return True
    return False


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


def _robot_description_xml(
    xacro_file: str,
    controllers_file: str,
) -> str:
    doc = xacro.process_file(
        xacro_file,
        mappings={
            'controllers_file': controllers_file,
            'simple_visuals': 'false',
        }
    )
    _strip_xml_comments(doc)
    return doc.documentElement.toxml()


def _runtime_world_path(base_world_file: str, model_template_file: str, controllers_file: str) -> str:
    model_xml = Path(model_template_file).read_text(encoding='utf-8').replace(
        '__CONTROLLERS_FILE__', controllers_file
    )

    world_tree = ET.parse(base_world_file)
    world_root = world_tree.getroot()
    world = world_root.find('world')
    if world is None:
        raise RuntimeError(f'Invalid world template: {base_world_file}')

    model_root = ET.fromstring(model_xml)
    model = model_root.find('model') if model_root.tag == 'sdf' else model_root
    if model is None or model.tag != 'model':
        raise RuntimeError(f'Invalid model template: {model_template_file}')

    world.append(model)

    runtime_world_path = f'/tmp/wheelchair_runtime_world_{os.getpid()}.sdf'
    world_tree.write(runtime_world_path, encoding='utf-8', xml_declaration=True)
    return runtime_world_path


def generate_launch_description():
    if not _has_library('libgazebo_ros2_control.so'):
        raise RuntimeError(
            'Missing Gazebo ros2_control plugin: libgazebo_ros2_control.so. '
            'Install it with: sudo apt install ros-humble-gazebo-ros2-control'
        )

    run_lqr = LaunchConfiguration('run_lqr')
    run_cascade = LaunchConfiguration('run_cascade')
    use_target_sender = LaunchConfiguration('use_target_sender')
    target_pos = LaunchConfiguration('target_pos')
    target_yaw = LaunchConfiguration('target_yaw')
    world_file = LaunchConfiguration('world_file')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    run_rviz = LaunchConfiguration('run_rviz')
    gazebo_verbose = LaunchConfiguration('gazebo_verbose')
    gazebo_software_rendering = LaunchConfiguration('gazebo_software_rendering')
    rmw_implementation = LaunchConfiguration('rmw_implementation')
    ros_localhost_only = LaunchConfiguration('ros_localhost_only')
    run_control_expr = PythonExpression([
        '"true" if ("', run_lqr, '" == "true" or "', run_cascade, '" == "true") else "false"'
    ])
    pause_without_control = PythonExpression([
        '"false" if ("', run_lqr, '" == "true" or "', run_cascade, '" == "true") else "true"'
    ])

    pkg_share = get_package_share_directory('wheelchair_gazebo_sim')
    xacro_file = os.path.join(pkg_share, 'urdf', 'wheelchair.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    base_world = '/usr/share/gazebo-11/worlds/empty.world'
    model_template = os.path.join(pkg_share, 'models', 'wheelchair', 'model.sdf.in')
    default_world = _runtime_world_path(base_world, model_template, controllers_file)
    rviz_config = os.path.join(pkg_share, 'rviz', 'wheelchair.rviz')
    gzclient_home = f'/tmp/wheelchair_gazebo_gui_home_{os.getpid()}'
    os.makedirs(os.path.join(gzclient_home, '.gazebo'), exist_ok=True)

    declare_args = [
        DeclareLaunchArgument(
            'run_lqr', default_value='false',
            description='是否同时启动 LQR 控制器'),
        DeclareLaunchArgument(
            'run_cascade', default_value='false',
            description='是否同时启动级联控制器'),
        DeclareLaunchArgument(
            'target_pos', default_value='0.0',
            description='目标位移 (m)'),
        DeclareLaunchArgument(
            'target_yaw', default_value='0.0',
            description='目标偏航角 (rad)'),
        DeclareLaunchArgument(
            'use_target_sender', default_value='false',
            description='是否启动内置 target_sender 持续发布 /target_pose'),
        DeclareLaunchArgument(
            'world_file', default_value=default_world,
            description='Gazebo 世界文件路径'),
        DeclareLaunchArgument(
            'gazebo_gui', default_value='true',
            description='是否启用 Gazebo 图形界面'),
        DeclareLaunchArgument(
            'run_rviz', default_value='true',
            description='是否启动 RViz2'),
        DeclareLaunchArgument(
            'gazebo_verbose', default_value='false',
            description='是否输出 Gazebo 详细日志'),
        DeclareLaunchArgument(
            'gazebo_software_rendering', default_value='true',
            description='是否对 gzclient 启用软件渲染'),
        DeclareLaunchArgument(
            'rmw_implementation', default_value='rmw_fastrtps_cpp',
            description='ROS 2 RMW 实现（网络兼容性建议 rmw_fastrtps_cpp）'),
        DeclareLaunchArgument(
            'ros_localhost_only', default_value='1',
            description='是否仅使用本机回环网络（1=是，0=否）'),
    ]

    robot_description = _robot_description_xml(xacro_file, controllers_file)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch', 'gzserver.launch.py',
            ])
        ]),
        launch_arguments={
            'pause': pause_without_control,
            'world': world_file,
            'verbose': gazebo_verbose,
        }.items(),
    )

    gzclient_hw = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        additional_env={
            'HOME': gzclient_home,
            'GAZEBO_MODEL_DATABASE_URI': '',
        },
        condition=launch.conditions.IfCondition(
            PythonExpression([
                '"true" if "', gazebo_gui, '" == "true" and "',
                gazebo_software_rendering, '" != "true" else "false"'
            ])
        ),
    )

    gzclient_sw = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        additional_env={
            'HOME': gzclient_home,
            'GAZEBO_MODEL_DATABASE_URI': '',
            'LIBGL_ALWAYS_SOFTWARE': '1',
            'QT_XCB_GL_INTEGRATION': 'none',
        },
        condition=launch.conditions.IfCondition(
            PythonExpression([
                '"true" if "', gazebo_gui, '" == "true" and "',
                gazebo_software_rendering, '" == "true" else "false"'
            ])
        ),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    js_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--switch-timeout', '120',
        ],
        output='screen',
        condition=launch.conditions.IfCondition(run_control_expr),
    )

    effort_ctrl = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'effort_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--switch-timeout', '120',
        ],
        output='screen',
        condition=launch.conditions.IfCondition(run_control_expr),
    )

    torque_bridge = Node(
        package='wheelchair_gazebo_sim',
        executable='torque_bridge',
        output='screen',
        respawn=True,
        respawn_delay=1.0,
        parameters=[{
            'wheel_radius': 0.15,
            'wheel_track': 0.50,
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'use_sim_time': True,
        }],
        condition=launch.conditions.IfCondition(run_control_expr),
    )

    static_joint_pub = Node(
        package='wheelchair_gazebo_sim',
        executable='publish_joint_states',
        output='screen',
        parameters=[{
            'rate': 20.0,
        }],
        condition=launch.conditions.UnlessCondition(run_control_expr),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=launch.conditions.IfCondition(run_rviz),
    )

    lqr_controller = Node(
        package='wheelchair_lqr_control',
        executable='lqr_controller',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('wheelchair_lqr_control'),
                'config',
                'lqr_params.yaml',
            ]),
            {'use_sim_time': True},
        ],
        condition=launch.conditions.IfCondition(run_lqr),
    )

    cascade_controller = Node(
        package='wheelchair_cascade_control',
        executable='cascade_controller',
        output='screen',
        respawn=True,
        respawn_delay=1.0,
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('wheelchair_cascade_control'),
                'config',
                'cascade_params.yaml',
            ]),
            {'use_sim_time': True},
        ],
        condition=launch.conditions.IfCondition(run_cascade),
    )

    target_sender = Node(
        package='wheelchair_gazebo_sim',
        executable='target_sender',
        output='screen',
        parameters=[{
            'position': target_pos,
            'yaw': target_yaw,
            'use_sim_time': True,
        }],
        condition=launch.conditions.IfCondition(
            PythonExpression([
                '"true" if (("', run_lqr, '" == "true" or "', run_cascade, '" == "true") and "',
                use_target_sender, '" == "true") else "false"'
            ])
        ),
    )

    js_broadcaster_delayed = TimerAction(period=3.0, actions=[js_broadcaster])

    effort_ctrl_delayed = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=js_broadcaster,
            on_exit=[effort_ctrl],
        )
    )

    lqr_stack_delayed = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=effort_ctrl,
            on_exit=[torque_bridge, target_sender],
        )
    )

    rviz_delayed = TimerAction(period=2.0, actions=[rviz2])
    static_joint_pub_delayed = TimerAction(period=2.0, actions=[static_joint_pub])
    lqr_controller_delayed = TimerAction(
        period=4.0,
        actions=[lqr_controller],
        condition=launch.conditions.IfCondition(run_lqr),
    )
    cascade_controller_delayed = TimerAction(
        period=4.0,
        actions=[cascade_controller],
        condition=launch.conditions.IfCondition(run_cascade),
    )

    return LaunchDescription(
        declare_args + [
            SetEnvironmentVariable(
                name='RMW_IMPLEMENTATION',
                value=rmw_implementation,
            ),
            SetEnvironmentVariable(
                name='ROS_LOCALHOST_ONLY',
                value=ros_localhost_only,
            ),
            SetEnvironmentVariable(
                name='GAZEBO_LOG_PATH',
                value='/tmp',
            ),
            gzserver,
            TimerAction(period=2.0, actions=[gzclient_hw, gzclient_sw]),
            robot_state_publisher,
            static_joint_pub_delayed,
            js_broadcaster_delayed,
            effort_ctrl_delayed,
            lqr_stack_delayed,
            lqr_controller_delayed,
            cascade_controller_delayed,
            rviz_delayed,
        ]
    )
