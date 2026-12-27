import atexit
import os
import subprocess
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression


def generate_launch_description():

    desc_dir = get_package_share_directory("bumperbot_description")
    ctrl_dir = get_package_share_directory("bumperbot_controller")
    fw_dir = get_package_share_directory("bumperbot_firmware")  

    wheel_radius_arg = DeclareLaunchArgument("wheel_radius", default_value="0.033")
    wheel_separation_arg = DeclareLaunchArgument("wheel_separation", default_value="0.1402")

    use_simple_controller_arg = DeclareLaunchArgument("use_simple_controller", default_value="true")

    use_lidar_arg = DeclareLaunchArgument("use_lidar", default_value="auto")

    use_ekf_tf_arg = DeclareLaunchArgument("use_ekf_tf", default_value="false")

    lidar_connected = "true" if os.path.exists("/dev/rplidar") else "false"

    start_lidar = PythonExpression([
        "'", LaunchConfiguration("use_lidar"), "'.lower() == 'true' or ('",
        LaunchConfiguration("use_lidar"), "'.lower() == 'auto' and '",
        lidar_connected, "' == 'true')"
    ])

    robot_description = ParameterValue(
        Command(["xacro ", os.path.join(desc_dir, "urdf", "bumperbot.urdf.xacro"),
                 " is_sim:=false"]),
        value_type=str)

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": False}],
        output="screen")
    
    # On the real robot the controller manager is its own node
    # (in simulation it lives inside Gazebo). Later entries override earlier ones.
  
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description},
            os.path.join(ctrl_dir, "config", "bumperbot_controllers_real.yaml"),
            {"use_sim_time": False, "update_rate": 50},
        ],
        output="screen")

    mpu6050 = Node(
        package="bumperbot_firmware",
        executable="mpu6050_driver.py",
        parameters=[{"frame_id": "imu_link",
                    "axis_map": ["-y", "-x", "-z"],
                    "accel_scale": [0.857, 0.857, 0.857]}],
        output="screen")
    
    release_lidar_port = ExecuteProcess(
        cmd=["bash", "-c", "pkill -TERM -f '[h]old_rplidar_off.py' || true; sleep 0.3"],
        output="screen",
        condition=IfCondition(start_lidar),
    )

    laser_driver = Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar_node",
        parameters=[os.path.join(fw_dir, "config", "rplidar_a1.yaml")],
        remappings=[("scan", "/scan_raw")],
        output="screen",
    )

    lidar_manager = Node(
        package="bumperbot_utils",
        executable="lidar_manager.py",
        name="lidar_manager",
        parameters=[{"initial_map_duration": 15.0, "idle_timeout": 300.0}],
        output="screen",
    )

    start_lidar_after_release = RegisterEventHandler(
        OnProcessExit(
            target_action=release_lidar_port,
            on_exit=[laser_driver, lidar_manager],
        )
    )

    def _rehold_lidar():
        import time
        if not os.path.exists("/dev/rplidar"):
            return
        time.sleep(0.3)
        already_running = subprocess.run(
            ["pgrep", "-f", "[h]old_rplidar_off.py"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        ).returncode == 0
        if not already_running:
            with open("/tmp/rplidar_rehold.log", "w") as log:
                subprocess.Popen(
                    ["/usr/bin/python3", "/usr/local/bin/hold_rplidar_off.py", "/dev/rplidar", "115200"],
                    start_new_session=True,
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=log,
                )

    atexit.register(_rehold_lidar)

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_dir, "launch", "controller.launch.py")),
        launch_arguments={
            "use_sim_time": "false",
            "wheel_radius": LaunchConfiguration("wheel_radius"),
            "wheel_separation": LaunchConfiguration("wheel_separation"),
            "controllers_file": os.path.join(ctrl_dir, "config", "bumperbot_controllers_real.yaml"),
            "use_simple_controller": LaunchConfiguration("use_simple_controller"),
            "use_ekf_tf": LaunchConfiguration("use_ekf_tf"),
        }.items())   

    return LaunchDescription([
        wheel_radius_arg,
        wheel_separation_arg,
        use_simple_controller_arg,
        use_lidar_arg,
        use_ekf_tf_arg,
        robot_state_publisher,
        controller_manager,
        mpu6050,
        release_lidar_port,
        start_lidar_after_release,
        controller,
    ])