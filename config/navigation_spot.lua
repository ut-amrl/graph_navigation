function deg2rad(deg)
    return deg * (math.pi / 180)
  end
  
  -- Spot + memo deployment (tmux/memo/.deployment.yaml).
  OSMPlannerParameters = {
    gps_topic = "/phone/gps_heading";  -- amrl_msgs/GPSMsg from gps_phone_interface
    gps_goals_topic = "/gps_goals";
    -- Relative to share/graph_navigation; osrm_maps links to memo_ws/data/osrm
    -- (scripts/download_osm_texas.sh: Texas, cbf foot profile, MLD).
    osrm_file = "osrm_maps/texas_foot_mld/texas-latest.osrm";
    -- Match memo_deployment/config/route_window.yaml and the checkpoint statistics.
    osrm_path_resolution = 8;
  }
  
  NavigationParameters = {
    laser_topics = {
      "/scan",         -- VLP16 (spot_velodyne)
      "/kinect_scan",  -- Azure Kinect depth_to_lidar
    };
    laser_frame = "base_link";
    -- odom_topic = "/jackal_velocity_controller/odom";
    odom_topic = "/odometry";  -- spot_driver
    localization_topic = "localization";
    image_topic = "/camera/rgb/image_raw/compressed";  -- Azure Kinect
    init_topic = "initialpose";
    enable_topic = "/autonomy_arbiter/enabled";  -- joystick
    dt = 0.10; -- 10 Hz
    max_linear_accel = 0.5;
    max_linear_decel = 0.5;
    max_linear_speed = 1.0;  -- Spot walking speed
    max_angular_accel = 0.5;
    max_angular_decel = 0.5;
    max_angular_speed = 1.0;
    carrot_dist = 8.0;  -- one OSM route spacing
    system_latency = 0.24;
    obstacle_margin = 0.15;
    num_options = 63;-- 31, 63;
    robot_width = 0.5;   -- Spot body
    robot_length = 1.1;
    robot_wheelbase = 0.6;
    base_link_offset = 0.0;  -- base_link at the body center
    max_free_path_length = 5.0;
    max_clearance = 1.0; -- was 1.0
    can_traverse_stairs = false;
    use_map_speed = true;
    target_dist_tolerance = 0.1;
    target_vel_tolerance = 0.1;
    target_angle_tolerance = 0.05;
    local_fov = deg2rad(120);
    use_kinect = true;
    camera_calibration_path = "config/camera_calibration_kinect.yaml";
    model_path = "";  -- only used by evaluator_type = "cost_map"
    evaluator_type = "linear"; -- linear, cost_map, cost_map_service
    -- learned: MemoMotionPlan action; retain its stamped plan and track it in the current frame.
    carrot_planner_type = "learned";
    language_goal_topic = "/memo/task";
    carrot_max_age_s = 1.5;  -- measured from the camera observation, not result arrival
    carrot_sync = false;    -- continuously request plans while tracking the last valid result
    carrot_reach_dist = 0.3;
    recovery_type = "none"; -- none, service (needs RecoveryParameters)
    intermediate_goal_tolerance = 10; -- final goal distance will be half this (meters)
    max_inflation_radius = 1;
    min_inflation_radius = 0.3;
    local_costmap_resolution = 0.01; -- for bev homography
    local_costmap_size = 20;
    global_costmap_resolution = 0.1;
    global_costmap_size_x = 128;
    global_costmap_size_y = 256;
    global_costmap_origin_x = -12.8;
    global_costmap_origin_y = 12.8;
    lidar_range_min = 0.5;
    lidar_range_max = 25.6;  -- VLP16 reaches ~100 m; capped at the costmap extent
    replan_dist = 2;
    object_lifespan = 15;
    inflation_coeff = 8;
    distance_weight = 3;
    recovery_carrot_dist = 0.7;
  };

  WaypointPlannerParameters = {
    action_name = "/memo/motion_plan";  -- memo_deployment/config/motion_planner.yaml action_name
    odom_frame = "odom";
    plan_frame = "base_link";
    timeout_s = 5.0;
    lookahead_m = 1.0;  -- target for FOV/turn-in-place; linear rollouts track the full prediction polyline
    goal_tolerance_m = 1.0;  -- final GPS destination; distinct from reaching a local plan endpoint
  };
  
  AckermannSampler = {
    max_curvature = 1.5;
    clearance_path_clip_fraction = 0.05;
    max_fov = deg2rad(110);
  };

  LinearEvaluator = {
    distance_weight = 2.0;       -- legacy carrot scoring; learned mode minimizes full-path ADE
    clearance_weight = 6.0;      -- legacy carrot scoring; learned mode uses clearance only for ADE ties
    clearance_weight_beta = 5.0;
    free_path_weight = 0.0;      -- no reward for long off-prediction arcs
    subopt = 0.0;
  };
  
  DeepCostMapEvaluatorService = {
    service_name = "/navigation/deep_cost_map_service";
  
    -- costmap params
    crop_params = {
      center_x = 128.0; -- pixels right
      center_y = 96.0; -- pixels down
      width = 128.0; -- pixels
      height = 64.0; -- pixels
      output_width = 512; -- pixels
      output_height = 256; -- pixels
    };
  
    bev_pixels_per_meter = 40; -- 10 * 4x upscaling 128 -> 512
    min_cost = 0.0;
    max_cost = 1.0;
    discount_factor = 0.95;
    rollout_density = 3;
  
    robot_inflation_radius = 1.0; -- percentage of robot width
    costmap_inflation_rate = 50; -- discount factor for merging maps
  
    angle_weight = 0.0;
    dist_to_goal_weight = 0.1;
    clearance_weight = 0.0;
    clearance_weight_beta = 0.0;
    fpl_weight = -0.3;
    learned_weight = 1.0;
    learned_weight_beta = 1.5;
  
    -- physical params
    base_link_offset_x = -0.1; -- m
    base_link_offset_y = 0.0; -- m
  
    -- visualization
    viz_radius = 3;
    viz_thickness = 2;
  };
  
