from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("urdf_launch"),
                    "launch",
                    "display.launch.py",
                ])
            ),
            launch_arguments={
                "urdf_package": "legged_robot_urdf",
                "urdf_package_path": "urdf/legged_robot.urdf",
                "rviz_config": PathJoinSubstitution([
                    FindPackageShare("urdf_launch"),
                    "config",
                    "urdf.rviz",
                ]),
                "jsp_gui": "true",
            }.items(),
        )
    ])
