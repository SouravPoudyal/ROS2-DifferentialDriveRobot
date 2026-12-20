import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_model_path = os.path.expanduser(
        "~/ROS2_Projects/ROS2_DifferentialDriveRobot/weights/yolov8m-worldv2.pt"
    )

    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock (true for Gazebo, false for real robot)",
    )
    use_compressed_arg = DeclareLaunchArgument(
        "use_compressed",
        default_value="true",
        description="Run local image_transport decompression from Pi JPEG stream",
    )
    image_topic_arg = DeclareLaunchArgument(
        "image_topic",
        default_value="/camera/image_local",
        description="Input raw image topic for YOLO (use /camera/image_raw in Gazebo)",
    )
    model_path_arg = DeclareLaunchArgument(
        "model_path",
        default_value=default_model_path,
        description="Absolute path to YOLO-World .pt weights",
    )
    conf_threshold_arg = DeclareLaunchArgument(
        "conf_threshold",
        default_value="0.08",
        description="YOLO detection confidence threshold",
    )
    enable_safety_stop_arg = DeclareLaunchArgument(
        "enable_safety_stop",
        default_value="true",
        description="Enable publishing /vision/safety_stop from detection_lidar_fusion",
    )
    safety_stop_distance_arg = DeclareLaunchArgument(
        "safety_stop_distance",
        default_value="0.50",
        description="Vision floor-hazard stop distance in meters",
    )
    republish_delay_arg = DeclareLaunchArgument(
            "republish_delay",
            default_value="12.0",
            description="Seconds to wait before starting camera_republish so YOLO finishes loading",
        )

    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    conf_threshold = ParameterValue(LaunchConfiguration("conf_threshold"), value_type=float)
    enable_safety_stop = ParameterValue(
        LaunchConfiguration("enable_safety_stop"), value_type=bool
    )
    safety_stop_distance = ParameterValue(
        LaunchConfiguration("safety_stop_distance"), value_type=float
    )

    # 1. Decompress Pi camera JPEG stream locally (skipped when use_compressed:=false)
    republish_node = Node(
        package="image_transport",
        executable="republish",
        name="camera_republish",
        arguments=["compressed", "raw"],
        remappings=[
            ("in/compressed", "/camera/image_raw/compressed"),
            ("out", "/camera/image_local"),
        ],
        condition=IfCondition(LaunchConfiguration("use_compressed")),
        output="screen",
    )

    delayed_republish = TimerAction(
            period=LaunchConfiguration("republish_delay"),
            actions=[republish_node],
        )

    # 2. YOLO-World open-vocabulary detector (CUDA GPU on laptop)
    yolo_node = Node(
        package="bumperbot_vision",
        executable="yolo_ultralytics_node.py",
        name="yolo_ultralytics_node",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "image_topic": LaunchConfiguration("image_topic"),
                "model_path": LaunchConfiguration("model_path"),
                "conf_threshold": conf_threshold,
                "custom_classes": [
                    "slipper",
                    "slippers",
                    "flip flop",
                    "sandal",
                    "croc",
                    "clog",
                    "shoe",
                    "footwear",
                    "fan",
                    "fan base",
                    "pedestal",
                    "stand",
                    "cable",
                    "bottle",
                    "chair",
                    "couch",
                    "person",
                ],
            }
        ],
        output="screen",
    )

    # 3. 2D detection + LiDAR + ground-plane ray fusion
    fusion_node = Node(
        package="bumperbot_vision",
        executable="detection_lidar_fusion",
        name="detection_lidar_fusion",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "target_frame": "map",
                "base_frame": "base_footprint",
                "safety_stop_topic": "/vision/safety_stop",
                "enable_ground_fallback": True,
                "enable_safety_stop": enable_safety_stop,
                "safety_stop_distance": safety_stop_distance,
                "marker_lifetime": 1.5,
            }
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            use_sim_time_arg,
            use_compressed_arg,
            image_topic_arg,
            model_path_arg,
            conf_threshold_arg,
            enable_safety_stop_arg,
            safety_stop_distance_arg,
            republish_delay_arg,
            delayed_republish,
            yolo_node,
            fusion_node,
        ]
    )