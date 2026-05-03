from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    amcl_params_file = LaunchConfiguration('amcl_params_file')
    map_server_params_file = LaunchConfiguration('map_server_params_file')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )
    declare_map = DeclareLaunchArgument(
        'map',
        description='Full path to map yaml file',
    )
    declare_amcl_params = DeclareLaunchArgument(
        'amcl_params_file',
        description='Full path to AMCL parameter file',
    )
    declare_map_server_params = DeclareLaunchArgument(
        'map_server_params_file',
        description='Full path to map server parameter file',
    )

    map_server = LifecycleNode(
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
    )

    amcl = LifecycleNode(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        namespace='',
        output='screen',
        parameters=[
            amcl_params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    lifecycle_manager_localization = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_map,
        declare_amcl_params,
        declare_map_server_params,
        map_server,
        amcl,
        lifecycle_manager_localization,
    ])

