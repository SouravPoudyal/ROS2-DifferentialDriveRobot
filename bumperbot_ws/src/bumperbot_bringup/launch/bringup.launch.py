import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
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

    use_sim = LaunchConfiguration("use_sim")
    use_joystick = LaunchConfiguration("use_joystick")
    use_rviz = LaunchConfiguration("use_rviz")
    use_localization = LaunchConfiguration("use_localization")
    use_trajectory = LaunchConfiguration("use_trajectory")
    use_noisy = LaunchConfiguration("use_noisy")
    use_lidar = LaunchConfiguration("use_lidar")

    use_lidar_arg = DeclareLaunchArgument(
        "use_lidar", default_value="auto",
        description="Start RPLIDAR on real robot: auto (if /dev/rplidar exists), true, or false")

    use_sim_arg = DeclareLaunchArgument(
        "use_sim", default_value="true",
        description="true: Gazebo simulation, false: real robot")
       
    use_joystick_arg = DeclareLaunchArgument(
        "use_joystick", default_value="false",
        description="Also start the joystick teleop")
    
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="false",
        description="Also start RViz")

    use_localization_arg = DeclareLaunchArgument(
        "use_localization", default_value="false",
        description="Also start the EKF and the IMU republisher (needs use_noisy:=true in simulation)")

    use_trajectory_arg = DeclareLaunchArgument(
        "use_trajectory", default_value="false",
        description="Also start the trajectory plotters (odometry, EKF, ground truth)")

    world_name_arg = DeclareLaunchArgument(
        "world_name", default_value="empty",
        description="World in bumperbot_description/worlds, without .world")
    
    noisy_declares = [DeclareLaunchArgument(k, default_value=v) for k, v in NOISY_DEFAULTS.items()]

    use_ekf_tf_arg = DeclareLaunchArgument("use_ekf_tf", default_value="false")
    
    simulated = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "simulated_robot.launch.py")),
    launch_arguments={
        "world_name": LaunchConfiguration("world_name"),
        **{k: LaunchConfiguration(k) for k in NOISY_DEFAULTS},
        "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
    }.items(),
    condition=IfCondition(use_sim))

    real = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_dir, "launch", "real_robot.launch.py")),
            launch_arguments={"use_lidar": use_lidar,
                              "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
                              "use_simple_controller": LaunchConfiguration("use_simple_controller"),
                              }.items(),
            condition=UnlessCondition(use_sim))

    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_dir, "launch", "joystick_teleop.launch.py")),
        launch_arguments={
            "use_sim_time": use_sim,
            "use_simple_controller": LaunchConfiguration("use_simple_controller"),
        }.items(),
        condition=IfCondition(use_joystick))

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(bringup_dir, "rviz", "bumperbot.rviz")],
        parameters=[{"use_sim_time": ParameterValue(use_sim, value_type=bool)}],
        output="screen",
        condition=IfCondition(use_rviz))

    # simulation: noisy controller output, real robot: the controller's own odometry
    odom_topic = PythonExpression([
        "'bumperbot_controller/odom_noisy' if ('", use_sim, "'.lower() == 'true' and '", use_noisy,
        "'.lower() == 'true') else 'bumperbot_controller/odom'"])

    localization = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([
                FindPackageShare("bumperbot_localization"), "launch", "local_localization.launch.py"])]),
            launch_arguments={
                "use_sim_time": use_sim,
                "odom_topic": odom_topic,
                "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
            }.items(),
            condition=IfCondition(use_localization))

    trajectory = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([
            FindPackageShare("bumperbot_utils"), "launch", "trajectories.launch.py"])]),
        launch_arguments={
            "use_sim_time": use_sim,
            "ground_truth": use_sim,                        # exists only in the simulation
            "noisy": LaunchConfiguration("use_noisy"),
        }.items(),
        condition=IfCondition(use_trajectory))
        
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
        simulated,
        real,
        joystick,
        rviz,
        localization,
        trajectory,

    ])
