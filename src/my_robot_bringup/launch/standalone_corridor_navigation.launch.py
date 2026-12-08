import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('my_robot_bringup')
    workspace_dir = os.path.normpath(
        os.path.join(bringup_share, '..', '..', '..', '..')
    )
    world_path = os.path.join(
        workspace_dir, 'dynamic_corridor', 'corridor_dynamic.world'
    )
    map_path = os.path.join(
        workspace_dir, 'dynamic_corridor', 'corridor_map.yaml'
    )
    base_launch = os.path.join(
        bringup_share, 'launch', 'maze_navigation.launch.py'
    )
    bridge_path = os.path.join(
        bringup_share, 'config', 'corridor_safe_bridge.yaml'
    )
    collision_params = os.path.join(
        bringup_share, 'config', 'standalone_collision_monitor.yaml'
    )
    collision_launch = os.path.join(
        get_package_share_directory('nav2_collision_monitor'),
        'launch', 'collision_monitor_node.launch.py'
    )


    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=world_path),
        DeclareLaunchArgument('map', default_value=map_path),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument(
            'collision_params', default_value=collision_params
        ),
        DeclareLaunchArgument('x', default_value='-4.3'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.11'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(base_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'map': LaunchConfiguration('map'),
                'slam': LaunchConfiguration('slam'),
                'controller': 'dwb',
                'bridge_config': bridge_path,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'rviz': LaunchConfiguration('rviz'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'yaw': LaunchConfiguration('yaw'),
            }.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(collision_launch),
            launch_arguments={
                'params_file': LaunchConfiguration('collision_params'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }.items(),
        ),
    ])
