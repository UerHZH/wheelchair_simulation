import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node



def generate_launch_description():
    bringup_share = get_package_share_directory('wheelchair_nav_bringup')
    sim_share = get_package_share_directory('wheelchair_gazebo_sim')
    default_map = os.path.join(bringup_share, 'maps', 'test_map.yaml')
    default_amcl_params = os.path.join(bringup_share, 'config', 'amcl.yaml')
    default_map_server_params = os.path.join(bringup_share, 'config', 'map_server.yaml')
    default_nav2_params = os.path.join(bringup_share, 'config', 'nav2_params.yaml')
    default_ekf_params = os.path.join(bringup_share, 'config', 'ekf_gps.yaml')
    default_rviz_config = os.path.join(bringup_share, 'rviz', 'nav_demo.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    amcl_params_file = LaunchConfiguration('amcl_params_file')
    map_server_params_file = LaunchConfiguration('map_server_params_file')
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    nav_rviz = LaunchConfiguration('nav_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config')
    gazebo_gui = LaunchConfiguration('gazebo_gui')
    world_file = LaunchConfiguration('world_file')
    gazebo_master_uri = LaunchConfiguration('gazebo_master_uri')
    map_to_odom_yaw = LaunchConfiguration('map_to_odom_yaw')
    use_gps_initialpose = LaunchConfiguration('use_gps_initialpose')
    use_ekf = LaunchConfiguration('use_ekf')
    use_amcl = LaunchConfiguration('use_amcl')
    ekf_params_file = LaunchConfiguration('ekf_params_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Full path to map yaml file',
    )
    declare_amcl_params = DeclareLaunchArgument(
        'amcl_params_file',
        default_value=default_amcl_params,
        description='Full path to AMCL parameter file',
    )
    declare_map_server_params = DeclareLaunchArgument(
        'map_server_params_file',
        default_value=default_map_server_params,
        description='Full path to map server parameter file',
    )
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=default_nav2_params,
        description='Full path to Nav2 parameter file',
    )
    declare_run_rviz = DeclareLaunchArgument(
        'nav_rviz',
        default_value='true',
        description='Launch RViz (Nav2 view)',
    )
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='RViz config path for navigation',
    )
    declare_gazebo_gui = DeclareLaunchArgument(
        'gazebo_gui',
        default_value='true',
        description='Launch Gazebo GUI',
    )
    declare_world_file = DeclareLaunchArgument(
        'world_file',
        default_value='',
        description='Gazebo world file path, empty means use sim.launch.py default world',
    )
    declare_gazebo_master_uri = DeclareLaunchArgument(
        'gazebo_master_uri',
        default_value='http://127.0.0.1:11345',
        description='Gazebo master URI; set another port if default is occupied',
    )
    declare_map_to_odom_yaw = DeclareLaunchArgument(
        'map_to_odom_yaw',
        default_value='0.0',
        description='Static map->odom yaw (rad) used in EKF mode',
    )
    declare_use_gps_initialpose = DeclareLaunchArgument(
        'use_gps_initialpose',
        default_value='true',
        description='Publish /initialpose from GPS to auto-initialize AMCL',
    )
    declare_use_amcl = DeclareLaunchArgument(
        'use_amcl',
        default_value='false',
        description='Use AMCL localization instead of EKF fusion',
    )
    declare_use_ekf = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='Enable robot_localization EKF fusion localization',
    )
    declare_ekf_params = DeclareLaunchArgument(
        'ekf_params_file',
        default_value=default_ekf_params,
        description='Full path to EKF/NavSat params file',
    )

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
            'use_ekf_odom': use_ekf,
            'ros_localhost_only': '1',
            'rmw_implementation': 'rmw_fastrtps_cpp',
        }.items(),
    )

    depthimage_to_laserscan_local = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan_local',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'scan_time': 0.15,
            # Narrow the scan band and ignore very near returns to avoid projecting the floor
            # into /scan, which can make Nav2 believe the path ahead is blocked.
            'range_min': 0.30,
            'range_max': 4.0,
            'scan_height': 1,
            'output_frame': 'base_link',
        }],
        remappings=[
            ('depth', '/depth_camera/depth/image_raw'),
            ('depth_camera_info', '/depth_camera/camera_info'),
            ('scan', '/scan'),
        ],
    )

    depthimage_to_laserscan_amcl = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan_amcl',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'scan_time': 0.15,
            # AMCL benefits from denser scan evidence than a single image row.
            'range_min': 0.45,
            'range_max': 4.0,
            'scan_height': 24,
            'output_frame': 'base_link',
        }],
        remappings=[
            ('depth', '/depth_camera/depth/image_raw'),
            ('depth_camera_info', '/depth_camera/camera_info'),
            ('scan', '/scan_amcl'),
        ],
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'localization.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_yaml_file,
            'amcl_params_file': amcl_params_file,
            'map_server_params_file': map_server_params_file,
        }.items(),
        condition=IfCondition(use_amcl),
    )

    map_server_ekf = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[
            map_server_params_file,
            {
                'use_sim_time': use_sim_time,
                'yaml_filename': map_yaml_file,
            },
        ],
        condition=IfCondition(use_ekf),
    )

    map_to_odom_ekf_identity = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', map_to_odom_yaw,
            '--frame-id', 'map', '--child-frame-id', 'odom'
        ],
        output='screen',
        condition=IfCondition(use_ekf),
    )

    lifecycle_manager_map_only_ekf = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server'],
        }],
        condition=IfCondition(use_ekf),
    )

    gps_initialpose = Node(
        package='wheelchair_nav_bringup',
        executable='gps_initialpose_bridge',
        name='gps_initialpose_bridge',
        output='screen',
        parameters=[{
            'frame_id': 'map',
            'gps_topic': '/gps/fix',
            'imu_topic': '/imu/data',
            'publish_hz': 1.0,
            'only_once': True,
            'use_imu_yaw': True,
            'position_convention': 'enu',
            'yaw_convention': 'enu',
            'covariance_xy': 0.15,
            'covariance_yaw': 0.25,
            'swap_xy': False,
            'x_sign': 1.0,
            'y_sign': 1.0,
            'yaw_sign': 1.0,
            'yaw_offset_deg': 0.0,
        }, {'use_sim_time': use_sim_time}],
        # Initial pose injection is only needed in AMCL mode.
        # Launch args are strings ("true"/"false"), so compare as strings here.
        condition=IfCondition(
            PythonExpression([
                '"', use_gps_initialpose, '" == "true" and "',
                use_amcl, '" == "true"',
            ])
        ),
    )

    gps_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'gps_fusion.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': ekf_params_file,
        }.items(),
        condition=IfCondition(use_ekf),
    )

    navigation_launch = TimerAction(
        # Let Gazebo + map_server + AMCL settle before Nav2 servers activate.
        period=12.0,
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
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(nav_rviz),
        )],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        declare_amcl_params,
        declare_map_server_params,
        declare_nav2_params,
        declare_run_rviz,
        declare_rviz_config,
        declare_gazebo_gui,
        declare_world_file,
        declare_gazebo_master_uri,
        declare_map_to_odom_yaw,
        declare_use_gps_initialpose,
        declare_use_amcl,
        declare_use_ekf,
        declare_ekf_params,
        sim_launch,
        depthimage_to_laserscan_local,
        depthimage_to_laserscan_amcl,
        localization_launch,
        map_server_ekf,
        map_to_odom_ekf_identity,
        lifecycle_manager_map_only_ekf,
        gps_fusion_launch,
        gps_initialpose,
        navigation_launch,
        rviz,
    ])
