from pathlib import Path

from navigation.reverse_arc_controller import choose_reverse_maneuver


PACKAGE_DIR = Path(__file__).parents[1]
CONFIG_DIR = PACKAGE_DIR / 'config'
LAUNCH_DIR = PACKAGE_DIR / 'launch'


def test_runtime_rates_and_ranges_match_boat_hardware():
    ekf = (CONFIG_DIR / 'ekf.yaml').read_text()
    slam = (CONFIG_DIR / 'slam_params.yaml').read_text()

    assert 'frequency: 10.0' in ekf
    assert 'scan_queue_size: 1' in slam
    assert 'max_laser_range: 10.0' in slam


def test_navigation_uses_external_slam_lifecycle_and_shortest_path_planner():
    planner = (CONFIG_DIR / 'planner_server.yaml').read_text()
    close_quarters = (CONFIG_DIR / 'planner_close_quarters.yaml').read_text()
    boat_bt = (CONFIG_DIR / 'navigate_to_pose_boat.xml').read_text()
    launch = (LAUNCH_DIR / 'nav2_stack.launch.py').read_text()
    managed_nodes_start = launch.index("'node_names': [")
    managed_nodes_end = launch.index(']', managed_nodes_start)
    managed_nodes = launch[managed_nodes_start:managed_nodes_end]

    assert 'nav2_smac_planner::SmacPlannerHybrid' in planner
    assert 'nav2_theta_star_planner::ThetaStarPlanner' not in planner
    assert 'motion_model_for_search: "DUBIN"' in planner
    assert 'minimum_turning_radius: 2.0' in planner
    assert 'minimum_turning_radius: 1.0' in close_quarters
    assert 'planner_plugins: ["GridBased"]' in planner
    assert 'allow_primitive_interpolation: true' in planner
    assert 'angle_quantization_bins: 100' in planner
    assert 'angle_quantization_bins: 72' in close_quarters
    assert 'resolution: 0.2' in close_quarters
    assert "namespace='close_quarters'" not in launch
    assert 'planner_close_quarters.yaml' in (PACKAGE_DIR / 'setup.py').read_text()
    reverse = (PACKAGE_DIR / 'navigation' / 'reverse_arc_controller.py').read_text()
    assert 'OnDemandPlanner(' in reverse
    assert 'MultiThreadedExecutor' in reverse
    assert "'close_quarters/planner_server'," not in managed_nodes
    assert 'analytic_expansion_max_length: 40.0' in planner
    assert 'smooth_path: false' in planner
    assert 'allow_unknown: true' in planner
    assert "'use_lifecycle_manager': 'true'" in launch
    assert managed_nodes.index("'slam_toolbox',") < managed_nodes.index("'planner_server',")
    assert "'default_nav_to_pose_bt_xml': navigate_to_pose_bt" in launch
    assert boat_bt.index('<BackUp ') < boat_bt.index('<Spin ')
    assert 'backup_dist="2.80"' in boat_bt
    assert 'backup_speed="0.20"' in boat_bt
    assert 'time_allowance="25.0"' in boat_bt
    assert '<Sequence name="NavigatePlannedRoute">' in boat_bt
    assert '<Fallback name="PlanForwardBeforeReversing">' in boat_bt
    assert 'server_name="/close_quarters/compute_path_to_pose"' in boat_bt
    assert '<PipelineSequence' not in boat_bt
    assert '<RateController' not in boat_bt


def test_global_costmap_fits_raspberry_pi_memory_budget():
    planner = (CONFIG_DIR / 'planner_server.yaml').read_text()

    assert 'width: 100' in planner
    assert 'height: 100' in planner
    assert 'resolution: 0.1' in planner


def test_lidar_obstacles_feed_both_costmaps_and_controller():
    controller = (CONFIG_DIR / 'controller_server.yaml').read_text()
    collision_monitor = (CONFIG_DIR / 'collision_monitor.yaml').read_text()
    planner = (CONFIG_DIR / 'planner_server.yaml').read_text()
    launch = (LAUNCH_DIR / 'nav2_stack.launch.py').read_text()

    assert 'plugins: ["obstacle_layer", "inflation_layer"]' in controller
    assert 'observation_sources: scan' in controller
    assert 'topic: /scan' in controller
    assert 'marking: true' in controller
    assert 'clearing: true' in controller
    assert 'max_obstacle_height: 2.0' in controller
    assert 'RegulatedPurePursuitController' in controller
    assert 'nav2_controller::PoseProgressChecker' in controller
    assert 'required_movement_angle: 0.08' in controller
    assert 'movement_time_allowance: 10.0' in controller
    assert 'yaw_goal_tolerance: 0.10' in controller
    assert 'use_rotate_to_heading: true' in controller
    assert 'allow_reversing: false' in controller
    assert 'lookahead_dist: 1.0' in controller
    assert 'max_robot_pose_search_dist: 2.0' in controller
    assert 'min_lookahead_dist: 0.75' in controller
    assert 'max_lookahead_dist: 2.0' in controller
    assert 'use_collision_detection: false' in controller
    assert controller.count('footprint: "[[0.28, 0.15]') == 1
    assert 'inflation_radius: 1.5' in controller
    assert 'plugins: ["obstacle_layer", "inflation_layer"]' in planner
    assert 'observation_sources: scan' in planner
    assert 'topic: /scan' in planner
    assert 'marking: true' in planner
    assert 'clearing: true' in planner
    assert 'max_obstacle_height: 2.0' in planner
    assert planner.count('footprint: "[[0.28, 0.15]') == 1
    assert 'inflation_radius: 3.0' in planner
    assert 'cost_scaling_factor: 1.0' in planner
    assert 'cmd_vel_in_topic: /cmd_vel_nav' in collision_monitor
    assert 'cmd_vel_out_topic: /cmd_vel' in collision_monitor
    assert 'action_type: approach' in collision_monitor
    assert 'time_before_collision: 3.0' in collision_monitor
    assert 'polygons: ["PolygonStop"]' in collision_monitor
    assert 'points: "[[0.20, 0.10]' in collision_monitor
    assert launch.count("remappings=[('/cmd_vel', '/cmd_vel_planner')]") == 2
    assert "executable='reverse_arc_controller'" in launch
    assert "'collision_monitor'," in launch


def test_reverse_arc_is_fast_stateful_and_geometry_driven():
    config = (CONFIG_DIR / 'reverse_arc_controller.yaml').read_text()
    setup = (PACKAGE_DIR / 'setup.py').read_text()

    assert 'radius: 2.0' in config
    assert 'heading_change: 1.5707963267948966' in config
    assert 'straight_reverse_distance: 2.8' in config
    assert 'reverse_speed: 0.5' in config
    assert 'angular_feedforward_gain: 1.65' in config
    assert 'forward_speed: 0.25' in config
    assert 'minimum_trigger_angular: 0.05' in config
    assert 'heading_tolerance: 0.03' in config
    assert 'maneuver_timeout: 25.0' in config
    assert 'arc_sample_step: 0.20' in config
    assert 'footprint_half_length: 0.30' in config
    assert 'footprint_half_width: 0.17' in config
    assert 'front_obstacle_distance: 1.5' in config
    assert 'front_obstacle_half_width: 0.4' in config
    controller = (
        PACKAGE_DIR / 'navigation' / 'reverse_arc_controller.py'
    ).read_text()
    assert 'OccupancyGrid, Odometry, Path' in controller
    assert "'/local_costmap/costmap'" in controller
    assert "LaserScan, '/scan'" in controller
    assert "Path, '/plan'" in controller
    assert "'straight': self.straight_cost()" in controller
    assert "'port': self.arc_cost(-1.0)" in controller
    assert "'starboard': self.arc_cost(1.0)" in controller
    assert 'requested_sign = self.obstacle_avoidance_sign()' in controller
    assert 'and command.linear.x < -0.01' in controller
    assert 'and abs(command.linear.x) > 0.01' not in controller
    assert 'and self.front_blocked()' in controller
    assert 'if self.scan_front_blocked()' in controller
    assert 'scan_points = self.scan_points()' in controller
    assert 'self.point_inside_footprint(' in controller
    assert 'self.arc_start_plan_generation + 1' in controller
    assert 'reverse_arc_controller = navigation.reverse_arc_controller:main' in setup


def test_reverse_maneuver_prefers_clearance_then_time():
    scores = {
        'straight': (1, 100, 120, 5.6),
        'port': (0, 40, 400, 6.3),
        'starboard': (3, 100, 500, 6.3),
    }
    assert choose_reverse_maneuver(scores) == 'port'

    clear = {
        'straight': (0, 60, 500, 5.6),
        'port': (0, 20, 100, 6.3),
        'starboard': (0, 20, 100, 6.3),
    }
    assert choose_reverse_maneuver(clear) == 'straight'


def test_reverse_maneuver_uses_requested_side_only_as_tie_breaker():
    tied = {
        'straight': (2, 100, 500, 5.6),
        'port': (0, 20, 100, 6.3),
        'starboard': (0, 20, 100, 6.3),
    }
    assert choose_reverse_maneuver(tied, -1.0) == 'port'
    assert choose_reverse_maneuver(tied, 1.0) == 'starboard'
