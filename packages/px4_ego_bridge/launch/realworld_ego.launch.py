import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('px4_ego_bridge')
    default_config = os.path.join(pkg_share, 'config', 'realworld_ego.yaml')

    enable_controller = LaunchConfiguration('enable_controller', default='false')
    flight_type = LaunchConfiguration('flight_type', default='1')
    max_vel = LaunchConfiguration('max_vel', default='0.5')
    max_acc = LaunchConfiguration('max_acc', default='0.8')
    obstacles_inflation = LaunchConfiguration('obstacles_inflation', default='0.15')
    use_distinctive_trajs = LaunchConfiguration('use_distinctive_trajs', default='false')
    enable_yaw_control = LaunchConfiguration('enable_yaw_control', default='false')
    config_file = LaunchConfiguration('config', default=default_config)

    args = [
        DeclareLaunchArgument('enable_controller', default_value='false',
                              description='Launch ego_offboard_tracker for flight (false for mapping/planning checks)'),
        DeclareLaunchArgument('flight_type', default_value='1',
                              description='1: manual RViz 2D Goal Pose (/goal_pose), 2: preset waypoints'),
        DeclareLaunchArgument('max_vel', default_value='0.5', description='Planner max velocity (m/s)'),
        DeclareLaunchArgument('max_acc', default_value='0.8', description='Planner max acceleration (m/s^2)'),
        DeclareLaunchArgument('obstacles_inflation', default_value='0.15',
                              description='Obstacle inflation radius (m)'),
        DeclareLaunchArgument('use_distinctive_trajs', default_value='false',
                              description='Enable multi-topology distinctive trajectory search'),
        DeclareLaunchArgument('enable_yaw_control', default_value='false',
                              description='Allow traj_server to command yaw toward trajectory direction'),
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Path to px4_ego_bridge YAML parameters'),
    ]

    odom_bridge_node = Node(
        package='px4_ego_bridge',
        executable='px4_odom_to_planner',
        name='px4_odom_to_planner',
        output='screen',
        parameters=[config_file],
    )

    ego_planner_node = Node(
        package='ego_planner',
        executable='ego_planner_node',
        name='drone_0_ego_planner_node',
        output='screen',
        remappings=[
            ('odom_world', '/planner/odom'),
            ('planning/bspline', '/drone_0_planning/bspline'),
            ('planning/data_display', '/drone_0_planning/data_display'),
            ('planning/broadcast_bspline_from_planner', '/broadcast_bspline'),
            ('planning/broadcast_bspline_to_planner', '/broadcast_bspline'),
            ('/move_base_simple/goal', '/goal_pose'),
            ('goal_point', '/drone_0_plan_vis/goal_point'),
            ('global_list', '/drone_0_plan_vis/global_list'),
            ('init_list', '/drone_0_plan_vis/init_list'),
            ('optimal_list', '/drone_0_plan_vis/optimal_list'),
            ('a_star_list', '/drone_0_plan_vis/a_star_list'),
            ('grid_map/odom', '/planner/odom'),
            ('grid_map/pose', '/planner/camera_pose'),
            ('grid_map/depth', '/camera/camera/depth/image_rect_raw'),
            ('grid_map/occupancy', '/drone_0_grid/grid_map/occupancy'),
            ('grid_map/occupancy_inflate', '/drone_0_grid/grid_map/occupancy_inflate'),
        ],
        parameters=[
            {'fsm/flight_type': flight_type},
            {'fsm/thresh_replan_time': 1.0},
            {'fsm/thresh_no_replan_meter': 1.0},
            {'fsm/planning_horizon': 4.5},
            {'fsm/planning_horizen_time': 3.0},
            {'fsm/emergency_time': 1.0},
            {'fsm/realworld_experiment': False},
            {'fsm/fail_safe': True},
            {'fsm/waypoint_num': 0},

            {'grid_map/resolution': 0.08},
            {'grid_map/map_size_x': 10.0},
            {'grid_map/map_size_y': 10.0},
            {'grid_map/map_size_z': 2.5},
            {'grid_map/local_update_range_x': 4.0},
            {'grid_map/local_update_range_y': 4.0},
            {'grid_map/local_update_range_z': 2.2},
            {'grid_map/obstacles_inflation': obstacles_inflation},
            {'grid_map/local_map_margin': 10},
            {'grid_map/ground_height': -0.5},
            # D430 infra1/depth calibrated intrinsics (848x480)
            {'grid_map/cx': 420.8411704997152},
            {'grid_map/cy': 235.28069738793752},
            {'grid_map/fx': 425.0334989633955},
            {'grid_map/fy': 424.12340252003156},
            {'grid_map/use_depth_filter': True},
            {'grid_map/depth_filter_tolerance': 0.15},
            {'grid_map/depth_filter_maxdist': 4.0},
            {'grid_map/depth_filter_mindist': 0.3},
            {'grid_map/depth_filter_margin': 2},
            {'grid_map/k_depth_scaling_factor': 1000.0},
            {'grid_map/skip_pixel': 4},
            {'grid_map/p_hit': 0.65},
            {'grid_map/p_miss': 0.35},
            {'grid_map/p_min': 0.12},
            {'grid_map/p_max': 0.90},
            {'grid_map/p_occ': 0.80},
            {'grid_map/min_ray_length': 0.3},
            {'grid_map/max_ray_length': 4.0},
            {'grid_map/virtual_ceil_height': 1.45},
            {'grid_map/visualization_truncate_height': 1.6},
            {'grid_map/show_occ_time': False},
            {'grid_map/pose_type': 1},
            {'grid_map/frame_id': 'world'},

            {'manager/max_vel': max_vel},
            {'manager/max_acc': max_acc},
            {'manager/max_jerk': 3.0},
            {'manager/control_points_distance': 0.3},
            {'manager/feasibility_tolerance': 0.05},
            {'manager/planning_horizon': 4.5},
            {'manager/use_distinctive_trajs': ParameterValue(use_distinctive_trajs, value_type=bool)},
            {'manager/drone_id': 0},

            {'optimization/lambda_smooth': 1.0},
            {'optimization/lambda_collision': 0.5},
            {'optimization/lambda_feasibility': 0.1},
            {'optimization/lambda_fitness': 1.0},
            {'optimization/dist0': 0.25},
            {'optimization/swarm_clearance': 0.5},
            {'optimization/max_vel': max_vel},
            {'optimization/max_acc': max_acc},

            {'bspline/limit_vel': max_vel},
            {'bspline/limit_acc': max_acc},
            {'bspline/limit_ratio': 1.1},

            {'prediction/obj_num': 0},
            {'prediction/lambda': 1.0},
            {'prediction/predict_rate': 1.0},
        ],
    )

    traj_server_node = Node(
        package='ego_planner',
        executable='traj_server',
        name='drone_0_traj_server',
        output='screen',
        remappings=[
            ('planning/bspline', '/drone_0_planning/bspline'),
            ('position_cmd', '/position_cmd'),
            ('odom_world', '/planner/odom'),
        ],
        parameters=[
            {'traj_server/time_forward': 1.0},
            {'traj_server/enable_yaw_control': enable_yaw_control},
        ],
    )

    tracker_node = Node(
        package='px4_ego_bridge',
        executable='ego_offboard_tracker',
        name='ego_offboard_tracker',
        output='screen',
        condition=IfCondition(enable_controller),
        parameters=[config_file],
    )

    return LaunchDescription(args + [
        odom_bridge_node,
        ego_planner_node,
        traj_server_node,
        tracker_node,
    ])
