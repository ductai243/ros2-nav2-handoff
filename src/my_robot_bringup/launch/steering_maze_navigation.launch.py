import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def launch_nav2(context):
    nav2_share = get_package_share_directory('nav2_bringup')
    default_params = os.path.join(nav2_share, 'params', 'nav2_params.yaml')

    with open(default_params, 'r', encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    slam_params_file = os.path.join(
        get_package_share_directory('slam_toolbox'),
        'config',
        'mapper_params_online_sync.yaml',
    )
    with open(slam_params_file, 'r', encoding='utf-8') as stream:
        slam_params = yaml.safe_load(stream)

    params['slam_toolbox'] = slam_params['slam_toolbox']
    slam = params['slam_toolbox']['ros__parameters']
    slam['base_frame'] = 'base_link'
    slam['odom_frame'] = 'odom'
    slam['map_frame'] = 'map'
    slam['scan_topic'] = '/scan'
    slam['max_laser_range'] = 10.0
    slam['minimum_time_interval'] = 0.2
    slam['minimum_travel_distance'] = 0.10
    slam['minimum_travel_heading'] = 0.10

    params['amcl']['ros__parameters']['base_frame_id'] = 'base_link'
    params['amcl']['ros__parameters']['scan_topic'] = '/scan'
    params['amcl']['ros__parameters']['update_min_d'] = 0.05
    params['amcl']['ros__parameters']['update_min_a'] = 0.05
    params['amcl']['ros__parameters']['max_beams'] = 120
    params['amcl']['ros__parameters']['min_particles'] = 800
    params['amcl']['ros__parameters']['max_particles'] = 3000

    params['bt_navigator']['ros__parameters']['robot_base_frame'] = 'base_link'
    params['bt_navigator']['ros__parameters']['odom_topic'] = '/odom'

    controller = params['controller_server']['ros__parameters']
    controller['general_goal_checker']['xy_goal_tolerance'] = 0.40
    controller['general_goal_checker']['yaw_goal_tolerance'] = 3.14
    controller['general_goal_checker']['stateful'] = True
    controller['FollowPath'] = {
        'plugin': (
            'nav2_regulated_pure_pursuit_controller::'
            'RegulatedPurePursuitController'
        ),
        'desired_linear_vel': 0.12,
        'lookahead_dist': 0.50,
        'min_lookahead_dist': 0.25,
        'max_lookahead_dist': 0.90,
        'lookahead_time': 1.5,
        'rotate_to_heading_angular_vel': 0.5,
        'transform_tolerance': 0.2,
        'use_velocity_scaled_lookahead_dist': True,
        'min_approach_linear_velocity': 0.05,
        'approach_velocity_scaling_dist': 0.6,
        'use_collision_detection': True,
        'max_allowed_time_to_collision_up_to_carrot': 1.0,
        'use_regulated_linear_velocity_scaling': True,
        'use_cost_regulated_linear_velocity_scaling': True,
        'regulated_linear_scaling_min_radius': 0.9,
        'regulated_linear_scaling_min_speed': 0.08,
        'use_rotate_to_heading': False,
        'allow_reversing': False,
    }

    footprint = '[[-0.30,-0.24],[-0.30,0.24],[0.30,0.24],[0.30,-0.24]]'
    for costmap_name in ('local_costmap', 'global_costmap'):
        costmap = params[costmap_name][costmap_name]['ros__parameters']
        costmap['robot_base_frame'] = 'base_link'
        costmap.pop('robot_radius', None)
        costmap['footprint'] = footprint
        costmap['footprint_padding'] = 0.02

    planner = params['planner_server']['ros__parameters']
    planner['GridBased'] = {
        'plugin': 'nav2_smac_planner/SmacPlannerHybrid',
        'tolerance': 0.25,
        'downsample_costmap': False,
        'downsampling_factor': 1,
        'allow_unknown': True,
        'max_iterations': 1000000,
        'max_on_approach_iterations': 1000,
        'terminal_checking_interval': 5000,
        'motion_model_for_search': 'DUBIN',
        'angle_quantization_bins': 72,
        'analytic_expansion_ratio': 3.5,
        'analytic_expansion_max_length': 3.0,
        'minimum_turning_radius': 0.40,
        'reverse_penalty': 2.0,
        'change_penalty': 0.2,
        'non_straight_penalty': 1.2,
        'cost_penalty': 2.0,
        'retrospective_penalty': 0.015,
        'lookup_table_size': 20.0,
        'cache_obstacle_heuristic': False,
        'smooth_path': True,
    }

    params['behavior_server']['ros__parameters']['robot_base_frame'] = 'base_link'

    smoother = params['velocity_smoother']['ros__parameters']
    smoother['odom_topic'] = '/odom'
    smoother['max_velocity'] = [0.15, 0.0, 0.50]
    smoother['min_velocity'] = [0.0, 0.0, -0.50]
    smoother['max_accel'] = [0.50, 0.0, 1.0]
    smoother['max_decel'] = [-0.50, 0.0, -1.0]

    for node_params in params.values():
        if isinstance(node_params, dict) and 'ros__parameters' in node_params:
            node_params['ros__parameters']['use_sim_time'] = True

    configured_file = tempfile.NamedTemporaryFile(
        mode='w', prefix='steering_nav2_', suffix='.yaml', delete=False
    )
    yaml.safe_dump(params, configured_file, sort_keys=False)
    configured_file.close()

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': configured_file.name,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam': LaunchConfiguration('slam'),
                'autostart': 'True',
                'use_composition': 'False',
            }.items(),
        )
    ]


def generate_launch_description():
    bringup_share = get_package_share_directory('my_robot_bringup')
    description_share = get_package_share_directory('steering_robot_description')
    nav2_share = get_package_share_directory('nav2_bringup')
    ros_gz_share = get_package_share_directory('ros_gz_sim')

    workspace_dir = os.path.normpath(
        os.path.join(bringup_share, '..', '..', '..', '..')
    )
    default_world = os.path.join(
        workspace_dir, 'map_maze', 'maze_model', 'maze.world'
    )
    default_map = os.path.join(workspace_dir, 'map_maze', 'maze.yaml')
    urdf_path = os.path.join(description_share, 'urdf', 'steer_bot.urdf.xacro')
    bridge_path = os.path.join(
        bringup_share, 'config', 'steering_maze_bridge.yaml'
    )
    rviz_path = os.path.join(nav2_share, 'rviz', 'nav2_default_view.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('use_sim_time', default_value='True'),
        DeclareLaunchArgument('slam', default_value='False'),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.11'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

        SetEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH',
            workspace_dir + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
        ),
        SetEnvironmentVariable(
            'IGN_GAZEBO_RESOURCE_PATH',
            workspace_dir + os.pathsep + os.environ.get('IGN_GAZEBO_RESOURCE_PATH', ''),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
            output='screen',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={
                'gz_args': [LaunchConfiguration('world'), ' -r']
            }.items(),
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'steer_bot',
                '-topic', 'robot_description',
                '-x', LaunchConfiguration('x'),
                '-y', LaunchConfiguration('y'),
                '-z', LaunchConfiguration('z'),
                '-Y', LaunchConfiguration('yaw'),
            ],
            output='screen',
        ),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': bridge_path}],
            output='screen',
        ),

        OpaqueFunction(function=launch_nav2),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_path],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
