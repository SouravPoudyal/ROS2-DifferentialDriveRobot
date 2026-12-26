import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

NOISY_DEFAULTS = {
    "use_noisy": "false",
    "noise_position_std": "0.0025", "noise_increment_ratio": "0.01", "noise_cpr": "1880.0",
    "noise_seed": "-1", "sample_rate_hz": "22.0", "sample_jitter_s": "0.0097",
    "slew_limit": "50.0", "lag_tau": "0.19", "min_speed": "1.0",
    "left_gain": "1.0", "right_gain": "0.991",
    "velocity_noise_ratio": "0.2",
    "use_simple_controller": "true",
}


def generate_launch_description():
    bringup_dir = get_package_share_directory("bumperbot_bringup")
    ctrl_dir = get_package_share_directory("bumperbot_controller")
    nav_dir = get_package_share_directory("bumperbot_navigation")

    use_sim = LaunchConfiguration("use_sim")
    use_joystick = LaunchConfiguration("use_joystick")
    use_rviz = LaunchConfiguration("use_rviz")
    use_localization = LaunchConfiguration("use_localization")
    use_trajectory = LaunchConfiguration("use_trajectory")
    use_noisy = LaunchConfiguration("use_noisy")
    use_lidar = LaunchConfiguration("use_lidar")

    # Navigation stack configurations
    nav_mode = LaunchConfiguration("nav_mode")
    map_name = LaunchConfiguration("map_name")
    use_nav2 = LaunchConfiguration("use_nav2")
    use_costmap = LaunchConfiguration("use_costmap")
    planner = LaunchConfiguration("planner")
    motion_planner = LaunchConfiguration("motion_planner")
    cost_weight = LaunchConfiguration("cost_weight")

    # --- Safety Stop (SSM) Arguments ---
    use_safety_stop = LaunchConfiguration("use_safety_stop")
    danger_distance = LaunchConfiguration("danger_distance")
    warning_distance = LaunchConfiguration("warning_distance")

    use_sim_bool = ParameterValue(use_sim, value_type=bool)

    # --- Base & Sensor Arguments ---
    use_lidar_arg = DeclareLaunchArgument(
        "use_lidar", default_value="auto",
        description="Start RPLIDAR on real robot: auto (if /dev/rplidar exists), true, or false",
    )
    use_sim_arg = DeclareLaunchArgument(
        "use_sim", default_value="true",
        description="true: Gazebo simulation, false: real robot",
    )
    use_joystick_arg = DeclareLaunchArgument(
        "use_joystick", default_value="false",
        description="Also start the joystick teleop",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="false",
        description="Also start RViz",
    )
    use_localization_arg = DeclareLaunchArgument(
        "use_localization", default_value="false",
        description="Also start the EKF and IMU republisher",
    )
    use_trajectory_arg = DeclareLaunchArgument(
        "use_trajectory", default_value="false",
        description="Also start the trajectory plotters (odometry, EKF, ground truth)",
    )
    world_name_arg = DeclareLaunchArgument(
        "world_name", default_value="empty",
        description="World in bumperbot_description/worlds, without .world",
    )
    use_ekf_tf_arg = DeclareLaunchArgument("use_ekf_tf", default_value="false")
    noisy_declares = [DeclareLaunchArgument(k, default_value=v) for k, v in NOISY_DEFAULTS.items()]

    # --- Navigation Arguments ---
    nav_mode_arg = DeclareLaunchArgument(
        "nav_mode", default_value="none",
        description="Global localization / mapping mode: none, amcl, or slam",
    )
    map_name_arg = DeclareLaunchArgument(
        "map_name", default_value="small_house",
        description="Map name for AMCL (used when nav_mode:=amcl)",
    )
    use_nav2_arg = DeclareLaunchArgument(
        "use_nav2", default_value="false",
        description="Start Nav2 stack (navigation.launch.py); disables standalone costmap/planners",
    )
    use_costmap_arg = DeclareLaunchArgument(
        "use_costmap", default_value="false",
        description="Start standalone nav2_costmap_2d (ignored if use_nav2:=true)",
    )
    planner_arg = DeclareLaunchArgument(
        "planner", default_value="none",
        description="Standalone global path planner: none, a_star, or dijkstra (ignored if use_nav2:=true)",
    )
    motion_planner_arg = DeclareLaunchArgument(
        "motion_planner", default_value="none",
        description="Standalone local controller: none, pure_pursuit, or pd (ignored if use_nav2:=true)",
    )
    cost_weight_arg = DeclareLaunchArgument(
        "cost_weight", default_value="0.2",
        description="Inflation cost weight for standalone costmap-aware A*/Dijkstra planners",
    )

    use_safety_stop_arg = DeclareLaunchArgument(
        "use_safety_stop", default_value="false",
        description="Start Speed & Separation Monitoring safety_stop_node",
    )
    danger_distance_arg = DeclareLaunchArgument(
        "danger_distance", default_value="0.26",
        description="Emergency stop radius in meters (triggers /safety_stop lock)",
    )
    warning_distance_arg = DeclareLaunchArgument(
        "warning_distance", default_value="0.50",
        description="Warning zone radius in meters",
    )

    # --- Robot Base (Sim vs Real) ---
    simulated = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "simulated_robot.launch.py")),
        launch_arguments={
            "world_name": LaunchConfiguration("world_name"),
            **{k: LaunchConfiguration(k) for k in NOISY_DEFAULTS},
            "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
        }.items(),
        condition=IfCondition(use_sim),
    )

    real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "real_robot.launch.py")),
        launch_arguments={
            "use_lidar": use_lidar,
            "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
            "use_simple_controller": LaunchConfiguration("use_simple_controller"),
        }.items(),
        condition=UnlessCondition(use_sim),
    )

    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_dir, "launch", "joystick_teleop.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim,
            "use_simple_controller": LaunchConfiguration("use_simple_controller"),
        }.items(),
        condition=IfCondition(use_joystick),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(bringup_dir, "rviz", "bumperbot.rviz")],
        parameters=[{"use_sim_time": use_sim_bool}],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    # --- Local Localization (EKF) ---
    odom_topic = PythonExpression([
        "'bumperbot_controller/odom_noisy' if ('", use_sim, "'.lower() == 'true' and '", use_noisy,
        "'.lower() == 'true') else 'bumperbot_controller/odom'",
    ])

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("bumperbot_localization"), "launch", "local_localization.launch.py"
            ])
        ]),
        launch_arguments={
            "use_sim_time": use_sim,
            "odom_topic": odom_topic,
            "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
        }.items(),
        condition=IfCondition(use_localization),
    )

    trajectory = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("bumperbot_utils"), "launch", "trajectories.launch.py"
            ])
        ]),
        launch_arguments={
            "use_sim_time": use_sim,
            "ground_truth": use_sim,
            "noisy": LaunchConfiguration("use_noisy"),
        }.items(),
        condition=IfCondition(use_trajectory),
    )

    # --- Speed & Separation Monitoring ---
    safety_stop = Node(
        package="bumperbot_utils",
        executable="safety_stop.py",
        name="safety_stop_node",
        parameters=[{
            "use_sim_time": use_sim_bool,
            "danger_distance": ParameterValue(danger_distance, value_type=float),
            "warning_distance": ParameterValue(warning_distance, value_type=float),
            "scan_topic": "/scan",
            "safety_stop_topic": "/safety_stop",
        }],
        output="screen",
        condition=IfCondition(use_safety_stop),
    )

    # --- Global Localization (AMCL) OR SLAM ---
    amcl = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("bumperbot_localization"), "launch", "global_localization.launch.py"
            ])
        ]),
        launch_arguments={
            "use_sim_time": use_sim,
            "map_name": map_name,
        }.items(),
        condition=IfCondition(PythonExpression(["'", nav_mode, "'.lower() == 'amcl'"])),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("bumperbot_mapping"), "launch", "slam.launch.py"
            ])
        ]),
        launch_arguments={
            "use_sim_time": use_sim,
        }.items(),
        condition=IfCondition(PythonExpression(["'", nav_mode, "'.lower() == 'slam'"])),
    )

    # --- Nav2 Stack (navigation.launch.py) ---
    nav2_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_dir, "launch", "navigation.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim,
        }.items(),
        condition=IfCondition(use_nav2),
    )

    # --- Legacy Standalone Costmap + Lifecycle Manager (disabled when use_nav2:=true) ---
    costmap_config = os.path.join(nav_dir, "config", "costmap.yaml")
    standalone_costmap_cond = IfCondition(
        PythonExpression(["'", use_costmap, "'.lower() == 'true' and '", use_nav2, "'.lower() == 'false'"])
    )

    costmap = Node(
        package="nav2_costmap_2d",
        executable="nav2_costmap_2d",
        parameters=[
            costmap_config,
            {"use_sim_time": use_sim_bool},
        ],
        output="screen",
        condition=standalone_costmap_cond,
    )

    costmap_lifecycle_manager = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_costmap",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim_bool,
                    "autostart": True,
                    "bond_timeout": 0.0,
                    "node_names": ["/costmap/costmap"],
                }],
            )
        ],
        condition=standalone_costmap_cond,
    )

    # --- Legacy Standalone Global Planners (disabled when use_nav2:=true) ---
    planner_map_topic = PythonExpression([
        "'/costmap/costmap' if '", use_costmap, "'.lower() == 'true' else '/map'"
    ])

    a_star_planner = Node(
        package="bumperbot_planning",
        executable="a_star_planner.py",
        name="a_star_node",
        parameters=[{
            "use_sim_time": use_sim_bool,
            "map_topic": planner_map_topic,
            "cost_weight": ParameterValue(cost_weight, value_type=float),
        }],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", planner, "'.lower() == 'a_star' and '", use_nav2, "'.lower() == 'false'"])
        ),
    )

    dijkstra_planner = Node(
        package="bumperbot_planning",
        executable="dijkstra_planner.py",
        name="dijkstra_node",
        parameters=[{
            "use_sim_time": use_sim_bool,
            "map_topic": planner_map_topic,
            "cost_weight": ParameterValue(cost_weight, value_type=float),
        }],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", planner, "'.lower() == 'dijkstra' and '", use_nav2, "'.lower() == 'false'"])
        ),
    )

    # --- Legacy Standalone Motion Planners (disabled when use_nav2:=true) ---
    active_path_topic = PythonExpression([
        "'/dijkstra/path' if '", planner, "'.lower() == 'dijkstra' else '/a_star/path'"
    ])

    pure_pursuit = Node(
        package="bumperbot_motion",
        executable="pure_pursuit.py",
        name="pure_pursuit_motion_planner_node",
        parameters=[{
            "use_sim_time": use_sim_bool,
            "path_topic": active_path_topic,
        }],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", motion_planner, "'.lower() == 'pure_pursuit' and '", use_nav2, "'.lower() == 'false'"])
        ),
    )

    pd_motion_planner = Node(
        package="bumperbot_motion",
        executable="pd_motion_planner.py",
        name="pd_motion_planner_node",
        parameters=[{
            "use_sim_time": use_sim_bool,
        }],
        remappings=[
            ("/a_star/path", active_path_topic),
        ],
        output="screen",
        condition=IfCondition(
            PythonExpression(["'", motion_planner, "'.lower() == 'pd' and '", use_nav2, "'.lower() == 'false'"])
        ),
    )

    return LaunchDescription([
        use_sim_arg,
        use_joystick_arg,
        use_rviz_arg,
        use_localization_arg,
        use_trajectory_arg,
        world_name_arg,
        use_lidar_arg,
        use_ekf_tf_arg,
        *noisy_declares,
        nav_mode_arg,
        map_name_arg,
        use_nav2_arg,
        use_costmap_arg,
        planner_arg,
        motion_planner_arg,
        cost_weight_arg,
        use_safety_stop_arg,
        danger_distance_arg,
        warning_distance_arg,
        simulated,
        real,
        joystick,
        rviz,
        localization,
        trajectory,
        amcl,
        slam,
        nav2_stack,
        costmap,
        costmap_lifecycle_manager,
        a_star_planner,
        dijkstra_planner,
        pure_pursuit,
        pd_motion_planner,
        safety_stop,
    ])