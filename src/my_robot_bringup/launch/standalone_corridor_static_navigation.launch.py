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
    static_world = os.path.join(
        workspace_dir, 'dynamic_corridor', 'corridor_static_obstacles.world'
    )
    static_map = os.path.join(
        workspace_dir, 'dynamic_corridor', 'corridor_static_map.yaml'
    )
    corridor_launch = os.path.join(
        bringup_share, 'launch', 'standalone_corridor_navigation.launch.py'
    )
    static_collision_params = os.path.join(
        bringup_share, 'config', 'static_collision_monitor.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=static_world),
        DeclareLaunchArgument('rviz', default_value='True'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(corridor_launch),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'map': static_map,
                'rviz': LaunchConfiguration('rviz'),
                'collision_params': static_collision_params,
            }.items(),
        ),
    ])
