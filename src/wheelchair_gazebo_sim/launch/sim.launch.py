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
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro


MODEL_VARIANTS = {
    'legacy': {
        'xacro': 'wheelchair.urdf.xacro',
        'model_subdir': 'wheelchair',
        'model_name': 'wheelchair',
        'initial_z': 0.45,
        'wheel_radius': 0.15,
        'wheel_track': 0.50,
    },
    'nav': {
        'xacro': 'wheelchair_nav.urdf.xacro',
        'model_subdir': 'wheelchair_nav',
        'model_name': 'wheelchair_nav',
        'initial_z': 0.42,
        'wheel_radius': 0.15,
        'wheel_track': 0.50,
    },
}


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

    if world.find("./plugin[@name='gazebo_ros_state']") is None:
        state_plugin = ET.Element(
            'plugin',
            {
                'name': 'gazebo_ros_state',
                'filename': 'libgazebo_ros_state.so',
            },
        )
        ros = ET.SubElement(state_plugin, 'ros')
        namespace = ET.SubElement(ros, 'namespace')
        namespace.text = '/gazebo'
        update_rate = ET.SubElement(state_plugin, 'update_rate')
        update_rate.text = '50.0'
        world.insert(0, state_plugin)

    world.append(model)

    runtime_world_path = f'/tmp/wheelchair_runtime_world_{os.getpid()}.sdf'
    world_tree.write(runtime_world_path, encoding='utf-8', xml_declaration=True)
    return runtime_world_path



def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')



def _launch_setup(context, *args, **kwargs):
    model_variant = LaunchConfiguration('model_variant').perform(context)
    if model_variant not in MODEL_VARIANTS:
        raise RuntimeError(
            f'Unsupported model_variant: {model_variant}. '
            f'Expected one of: {", ".join(MODEL_VARIANTS.keys())}'
        )

    variant = MODEL_VARIANTS[model_variant]

    run_lqr_enabled = _as_bool(LaunchConfiguration('run_lqr').perform(context))
    run_cascade_enabled = _as_bool(LaunchConfiguration('run_cascade').perform(context))
    use_target_sender_enabled = _as_bool(LaunchConfiguration('use_target_sender').perform(context))
    use_ekf_odom_enabled = _as_bool(LaunchConfiguration('use_ekf_odom').perform(context))
    kill_existing_gazebo_enabled = _as_bool(
        LaunchConfiguration('kill_existing_gazebo').perform(context)
    )
    gazebo_gui_enabled = _as_bool(LaunchConfiguration('gazebo_gui').perform(context))
    run_rviz_enabled = _as_bool(LaunchConfiguration('run_rviz').perform(context))
    gazebo_software_rendering_enabled = _as_bool(
        LaunchConfiguration('gazebo_software_rendering').perform(context)
    )
    gazebo_verbose_value = LaunchConfiguration('gazebo_verbose').perform(context)
    world_file_override = LaunchConfiguration('world_file').perform(context).strip()

    run_control = run_lqr_enabled or run_cascade_enabled or model_variant == 'nav'

    pkg_share = get_package_share_directory('wheelchair_gazebo_sim')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')
    base_world = os.path.join(pkg_share, 'worlds', 'wheelchair_world.sdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'wheelchair.rviz')
    gzclient_home = f'/tmp/wheelchair_gazebo_gui_home_{os.getpid()}'
    os.makedirs(os.path.join(gzclient_home, '.gazebo'), exist_ok=True)

    xacro_file = os.path.join(pkg_share, 'urdf', variant['xacro'])
    model_template = os.path.join(pkg_share, 'models', variant['model_subdir'], 'model.sdf.in')
    selected_world = world_file_override or base_world
    if not os.path.isfile(selected_world):
        raise RuntimeError(f'World file not found: {selected_world}')
    world_path = _runtime_world_path(selected_world, model_template, controllers_file)
    robot_description = _robot_description_xml(xacro_file, controllers_file)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'),
                'launch', 'gzserver.launch.py',
            ])
        ]),
        launch_arguments={
            'pause': 'false' if run_control else 'true',
            'world': world_path,
            'verbose': gazebo_verbose_value,
        }.items(),
    )

    actions = [
        LogInfo(msg=f'[sim.launch] model_variant={model_variant} model={variant["model_name"]} world={world_path}')
    ]
    if kill_existing_gazebo_enabled:
        kill_existing = ExecuteProcess(
            cmd=['bash', '-lc', 'pkill -9 -f gzserver || true; pkill -9 -f gzclient || true'],
            output='screen',
        )
        actions.append(kill_existing)
        actions.append(
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=kill_existing,
                    on_exit=[gzserver],
                )
            )
        )
    else:
        actions.append(gzserver)

    if gazebo_gui_enabled:
        gzclient_env = {
            'HOME': gzclient_home,
            'GAZEBO_MODEL_DATABASE_URI': '',
        }
        if gazebo_software_rendering_enabled:
            gzclient_env.update({
                'LIBGL_ALWAYS_SOFTWARE': '1',
                'QT_XCB_GL_INTEGRATION': 'none',
            })

        gzclient = ExecuteProcess(
            cmd=['gzclient'],
            output='screen',
            additional_env=gzclient_env,
        )
        actions.append(TimerAction(period=2.0, actions=[gzclient]))

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )
    actions.append(robot_state_publisher)

    static_joint_pub = Node(
        package='wheelchair_gazebo_sim',
        executable='publish_joint_states',
        output='screen',
        parameters=[{
            'rate': 20.0,
        }],
    )

    if not run_control:
        actions.append(TimerAction(period=2.0, actions=[static_joint_pub]))
    else:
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
        )

        velocity_ctrl = Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'velocity_controller',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '120',
                '--switch-timeout', '120',
            ],
            output='screen',
        )

        velocity_bridge = Node(
            package='wheelchair_gazebo_sim',
            executable='velocity_bridge',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                'wheel_radius': variant['wheel_radius'],
                'wheel_track': variant['wheel_track'],
                'odom_frame': 'odom',
                'base_frame': 'base_link',
                'publish_tf': not use_ekf_odom_enabled,
                'model_name': variant['model_name'],
                'use_ground_truth_pose': True,
                'left_wheel_velocity_sign': -1.0,
                'right_wheel_velocity_sign': -1.0,
                'use_sim_time': True,
            }],
        )

        cmd_vel_bridge = Node(
            package='wheelchair_gazebo_sim',
            executable='cmd_vel_bridge',
            output='screen',
            respawn=True,
            respawn_delay=1.0,
            parameters=[{
                'wheel_radius': variant['wheel_radius'],
                'wheel_track': variant['wheel_track'],
                'left_wheel_command_sign': 1.0,
                'right_wheel_command_sign': 1.0,
                'use_sim_time': True,
            }],
        )

        on_velocity_ctrl_exit = [velocity_bridge]

        if model_variant == 'nav':
            on_velocity_ctrl_exit.append(cmd_vel_bridge)

        if run_lqr_enabled or run_cascade_enabled:
            episode_reset_manager = Node(
                package='wheelchair_gazebo_sim',
                executable='episode_reset_manager',
                output='screen',
                respawn=True,
                respawn_delay=1.0,
                parameters=[{
                    'model_name': variant['model_name'],
                    'reference_frame': 'world',
                    'initial_x': 0.0,
                    'initial_y': 0.0,
                    'initial_z': variant['initial_z'],
                    'initial_roll_deg': 0.0,
                    'initial_pitch_deg': 0.0,
                    'initial_yaw_deg': 0.0,
                    'use_sim_time': True,
                }],
            )
            on_velocity_ctrl_exit.append(episode_reset_manager)

        if (run_lqr_enabled or run_cascade_enabled) and use_target_sender_enabled:
            target_sender = Node(
                package='wheelchair_gazebo_sim',
                executable='target_sender',
                output='screen',
                parameters=[{
                    'position': LaunchConfiguration('target_pos'),
                    'yaw': LaunchConfiguration('target_yaw'),
                    'use_sim_time': True,
                }],
            )
            on_velocity_ctrl_exit.append(target_sender)

        actions.extend([
            TimerAction(period=3.0, actions=[js_broadcaster]),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=js_broadcaster,
                    on_exit=[velocity_ctrl],
                )
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=velocity_ctrl,
                    on_exit=on_velocity_ctrl_exit,
                )
            ),
        ])

        if run_lqr_enabled:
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
            )
            actions.append(TimerAction(period=4.0, actions=[lqr_controller]))

        if run_cascade_enabled:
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
            )
            actions.append(TimerAction(period=4.0, actions=[cascade_controller]))

    if run_rviz_enabled:
        rviz2 = Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
            parameters=[{'use_sim_time': True}],
        )
        actions.append(TimerAction(period=2.0, actions=[rviz2]))

    return actions



def generate_launch_description():
    if not _has_library('libgazebo_ros2_control.so'):
        raise RuntimeError(
            'Missing Gazebo ros2_control plugin: libgazebo_ros2_control.so. '
            'Install it with: sudo apt install ros-humble-gazebo-ros2-control'
        )

    declare_args = [
        DeclareLaunchArgument(
            'model_variant', default_value='legacy',
            description='机器人模型变体：legacy=平衡轮椅，nav=导航轮椅'),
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
            'use_ekf_odom', default_value='false',
            description='是否由 EKF 发布 odom->base_link TF'),
        DeclareLaunchArgument(
            'world_file', default_value='',
            description='Gazebo 世界文件路径；留空时按 model_variant 自动生成'),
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
        DeclareLaunchArgument(
            'gazebo_master_uri', default_value='http://127.0.0.1:11345',
            description='Gazebo master URI; change port when 11345 is occupied'),
        DeclareLaunchArgument(
            'kill_existing_gazebo', default_value='true',
            description='Kill existing gzserver/gzclient before launching to avoid master port conflicts'),
    ]

    return LaunchDescription(
        declare_args + [
            SetEnvironmentVariable(
                name='RMW_IMPLEMENTATION',
                value=LaunchConfiguration('rmw_implementation'),
            ),
            SetEnvironmentVariable(
                name='ROS_LOCALHOST_ONLY',
                value=LaunchConfiguration('ros_localhost_only'),
            ),
            SetEnvironmentVariable(
                name='GAZEBO_MASTER_URI',
                value=LaunchConfiguration('gazebo_master_uri'),
            ),
            SetEnvironmentVariable(
                name='GAZEBO_LOG_PATH',
                value='/tmp',
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
