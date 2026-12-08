import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def launch_nav2(context):
    nav2_share = get_package_share_directory('nav2_bringup')
    default_params = os.path.join(nav2_share, 'params', 'nav2_params.yaml')

    rewritten_params = RewrittenYaml(
        source_file=default_params,
        param_rewrites={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_base_frame': 'base_footprint',
            # Covers the 0.6 x 0.4 m chassis and the wheel collision geometry.
            'robot_radius': '0.38',
            'odom_topic': '/odom',
            'scan_topic': '/scan',
            'controller_frequency': '20.0',
            # Applies to DWB and MPPI: waiting or moving slowly near an obstacle
            # must not be mistaken for a stuck robot.
            'required_movement_radius': '0.10',
            'movement_time_allowance': '60.0',
            'update_frequency': '10.0',
            'publish_frequency': '5.0',
            'obstacle_max_range': '8.0',
            'raytrace_max_range': '10.0',
            'inflation_radius': '0.45',
            # Higher means inflated cost decays faster away from an obstacle.
            'cost_scaling_factor': '7.0',
            'max_vel_x': '0.22',
            'max_vel_theta': '0.8',
        },
        convert_types=True,
    ).perform(context)

    custom_params = rewritten_params
    if LaunchConfiguration('controller').perform(context).lower() == 'mppi':
        with open(rewritten_params, 'r', encoding='utf-8') as params_file:
            params = yaml.safe_load(params_file)

        controller = params['controller_server']['ros__parameters']
        # Waiting for a moving obstacle is valid behavior in the corridor.
        # Do not let the progress checker abort MPPI while it is yielding.
        controller['progress_checker']['required_movement_radius'] = 0.10
        controller['progress_checker']['movement_time_allowance'] = 60.0
        controller['FollowPath'] = {
            'plugin': 'nav2_mppi_controller::MPPIController',
            'time_steps': 60,
            'model_dt': 0.05,
            'batch_size': 2000,
            'iteration_count': 1,
            'vx_std': 0.35,
            'vy_std': 0.0,
            'wz_std': 0.35,
            'vx_max': 0.95,
            'vx_min': 0.0,
            'vy_max': 0.0,
            'wz_max': 0.9,
            'ax_max': 3.0,
            'ax_min': -3.0,
            'ay_max': 0.0,
            'ay_min': 0.0,
            'az_max': 1.8,
            'prune_distance': 1.8,
            'transform_tolerance': 0.2,
            'temperature': 0.3,
            'gamma': 0.015,
            'motion_model': 'DiffDrive',
            'visualize': False,
            'regenerate_noises': True,
            # 60 x 0.05 s gives MPPI a 3 second prediction horizon.
            'critics': [
                'ConstraintCritic', 'ObstaclesCritic', 'CostCritic',
                'GoalCritic', 'GoalAngleCritic', 'PathAlignCritic',
                'PathFollowCritic', 'PathAngleCritic', 'PreferForwardCritic',
            ],
            'ConstraintCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 4.0,
            },
            'ObstaclesCritic': {
                'enabled': True, 'cost_power': 1,
                'repulsion_weight': 0.7, 'critical_weight': 12.0,
                # This robot uses robot_radius in both costmaps, not a polygon footprint.
                'consider_footprint': False,
                'collision_cost': 1000000.0,
                'collision_margin_distance': 0.04,
                'near_goal_distance': 0.5,
            },
            'CostCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 2.0,
                'near_collision_cost': 253, 'critical_cost': 300.0,
                'consider_footprint': False,
                'collision_cost': 1000000.0,
                'near_goal_distance': 0.5, 'trajectory_point_step': 2,
            },
            'GoalCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                'threshold_to_consider': 1.4,
            },
            'GoalAngleCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 3.0,
                'threshold_to_consider': 0.5,
            },
            'PreferForwardCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                'threshold_to_consider': 0.5,
            },
            'PathAlignCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 7.0,
                'max_path_occupancy_ratio': 0.08,
                'trajectory_point_step': 4, 'threshold_to_consider': 0.5,
                'offset_from_furthest': 20,
                'use_path_orientations': False,
            },
            'PathFollowCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 5.0,
                'offset_from_furthest': 5, 'threshold_to_consider': 1.4,
            },
            'PathAngleCritic': {
                'enabled': True, 'cost_power': 1, 'cost_weight': 2.0,
                'offset_from_furthest': 4, 'threshold_to_consider': 0.5,
                'max_angle_to_furthest': 1.0, 'mode': 0,
            },
        }

        velocity_smoother = params['velocity_smoother']['ros__parameters']
        velocity_smoother['max_velocity'] = [0.95, 0.0, 0.9]
        velocity_smoother['min_velocity'] = [-0.20, 0.0, -0.9]
        velocity_smoother['max_accel'] = [3.0, 0.0, 1.8]
        velocity_smoother['max_decel'] = [-3.0, 0.0, -1.8]

        # Do not retain old positions of moving objects in the rolling costmap.
        local_costmap = params['local_costmap']['local_costmap']['ros__parameters']
        local_scan = local_costmap['voxel_layer']['scan']
        local_scan['clearing'] = True
        local_scan['marking'] = True
        local_scan['observation_persistence'] = 0.0
        local_scan['expected_update_rate'] = 0.1

        generated = tempfile.NamedTemporaryFile(
            mode='w', prefix='standalone_mppi_', suffix='.yaml', delete=False
        )
        yaml.safe_dump(params, generated, sort_keys=False)
        generated.close()
        custom_params = generated.name

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_share, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': custom_params,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam': LaunchConfiguration('slam'),
                'autostart': 'True',
                'use_composition': 'False',
            }.items(),
        )
    ]


def generate_launch_description():
    bringup_share = get_package_share_directory('my_robot_bringup')
    description_share = get_package_share_directory('my_robot_description')
    nav2_share = get_package_share_directory('nav2_bringup')

    workspace_dir = os.path.normpath(
        os.path.join(bringup_share, '..', '..', '..', '..')
    )
    default_world = os.path.join(
        workspace_dir, 'map_maze', 'maze_model', 'maze.world'
    )
    default_map = os.path.join(workspace_dir, 'map_maze', 'maze.yaml')
    urdf_path = os.path.join(
        description_share, 'urdf', 'standalone_base.urdf.xacro'
    )
    bridge_path = os.path.join(bringup_share, 'config', 'maze_bridge.yaml')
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
        DeclareLaunchArgument('controller', default_value='dwb'),
        DeclareLaunchArgument('bridge_config', default_value=bridge_path),
        DeclareLaunchArgument('rviz', default_value='True'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.15'),
        DeclareLaunchArgument('yaw', default_value='0.0'),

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
                os.path.join(
                    get_package_share_directory('ros_gz_sim'),
                    'launch',
                    'gz_sim.launch.py',
                )
            ),
            launch_arguments={
                'gz_args': [LaunchConfiguration('world'), ' -r']
            }.items(),
        ),

        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'my_robot',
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
            parameters=[{'config_file': LaunchConfiguration('bridge_config')}],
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
