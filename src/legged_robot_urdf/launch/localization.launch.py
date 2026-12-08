from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('legged_robot_urdf')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('x', default_value='-6.7'),
        DeclareLaunchArgument('y', default_value='-1.45'),
        DeclareLaunchArgument('z', default_value='0.98'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    package_share,
                    'launch',
                    'navigation.launch.py',
                ])
            ),
            launch_arguments={
                'map': PathJoinSubstitution([
                    package_share,
                    'maps',
                    'garden_map.yaml',
                ]),
                'slam': 'False',
                'rviz': LaunchConfiguration('rviz'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'yaw': LaunchConfiguration('yaw'),
            }.items(),
        ),
    ])
