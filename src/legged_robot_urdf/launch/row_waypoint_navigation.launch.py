from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('legged_robot_urdf')
    localization_launch = PathJoinSubstitution([
        package_share, 'launch', 'localization.launch.py'
    ])
    default_waypoints = PathJoinSubstitution([
        package_share, 'config', 'row_waypoints.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('waypoint_file', default_value=default_waypoints),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch),
            launch_arguments={
                'rviz': LaunchConfiguration('rviz'),
            }.items(),
        ),

        Node(
            package='legged_robot_urdf',
            executable='row_waypoint_mission.py',
            name='row_waypoint_mission',
            parameters=[{
                'waypoint_file': LaunchConfiguration('waypoint_file'),
                'use_sim_time': True,
            }],
            output='screen',
            emulate_tty=True,
        ),
    ])
