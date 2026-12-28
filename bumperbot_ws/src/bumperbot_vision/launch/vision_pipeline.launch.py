import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_model_path = os.path.expanduser(
    "~/ROS2_Projects/ROS2_DifferentialDriveRobot/weights/yolov8m-worldv2-bumperbot.pt"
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
            default_value="",
            description="Optional override for input image topic (auto-selects /camera/image_local if use_compressed:=true else /camera/image_raw)",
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
    imgsz_arg = DeclareLaunchArgument(
        "imgsz",
        default_value="640",
        description="YOLO inference input size (640 for real robot, 416 or 320 for Gazebo)",
    )
    enable_tracking_arg = DeclareLaunchArgument(
        "enable_tracking",
        default_value="true",
        description="Enable standalone ByteTrack multi-object tracking node",
    )
    min_track_hits_arg = DeclareLaunchArgument(
        "min_track_hits",
        default_value="3",
        description="Minimum consecutive hits before publishing a tracked detection",
    )
    max_fps_arg = DeclareLaunchArgument(
        "max_fps",
        default_value="10.0",
        description="Max YOLO inference FPS (0.0 = uncapped)",
    )
    enable_prediction_arg = DeclareLaunchArgument(
        "enable_prediction",
        default_value="true",
        description="Enable dynamic vs. static obstacle velocity prediction",
    )
    enable_prediction = LaunchConfiguration("enable_prediction")
    max_fps = ParameterValue(LaunchConfiguration("max_fps"), value_type=float)
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    conf_threshold = ParameterValue(LaunchConfiguration("conf_threshold"), value_type=float)
    enable_safety_stop = ParameterValue(
        LaunchConfiguration("enable_safety_stop"), value_type=bool
    )
    safety_stop_distance = ParameterValue(
        LaunchConfiguration("safety_stop_distance"), value_type=float
    )
    imgsz = ParameterValue(LaunchConfiguration("imgsz"), value_type=int)
    min_track_hits = ParameterValue(LaunchConfiguration("min_track_hits"), value_type=int)

    # Route YOLO output to ByteTrack when tracking is enabled, otherwise directly to fusion
    yolo_output_topic = PythonExpression(
        [
            "'/vision/detections_raw' if '",
            LaunchConfiguration("enable_tracking"),
            "'.lower() == 'true' else '/vision/detections_2d'",
        ]
    )
    resolved_image_topic = PythonExpression(
            [
                "'",
                LaunchConfiguration("image_topic"),
                "' if '",
                LaunchConfiguration("image_topic"),
                "' != '' else ('/camera/image_local' if '",
                LaunchConfiguration("use_compressed"),
                "'.lower() == 'true' else '/camera/image_raw')",
            ]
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
                "image_topic": resolved_image_topic,
                "output_topic": yolo_output_topic,
                "model_path": LaunchConfiguration("model_path"),
                "conf_threshold": conf_threshold,
                "imgsz": imgsz,
                "max_fps": max_fps,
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

    # 3. Standalone ByteTrack multi-object tracker (skipped when enable_tracking:=false)
    bytetrack_node = Node(
        package="bumperbot_vision",
        executable="bytetrack_node.py",
        name="bytetrack_node",
        condition=IfCondition(LaunchConfiguration("enable_tracking")),
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "image_topic": resolved_image_topic,
                "input_topic": "/vision/detections_raw",
                "output_topic": "/vision/detections_2d",
                "min_track_hits": min_track_hits,
                "publish_image": True,
            }
        ],
        output="screen",
    )

    # 4. 2D detection + LiDAR + ground-plane ray fusion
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
                    "max_depth": 10.0,
                    "max_ground_depth": 6.0,
                    "inner_box_ratio": 0.75,
                    "min_inlier_points": 1,
                }
            ],
            output="screen",
        )

    predictor_node = Node(
            package="bumperbot_vision",
            executable="dynamic_obstacle_predictor.py",
            name="dynamic_obstacle_predictor",
            condition=IfCondition(enable_prediction),
            parameters=[
                {
                    "use_sim_time": use_sim_time,
                    "input_topic": "/vision/detections_3d",
                    "map_frame": "map",
                    "base_frame": "base_footprint",
                    "moving_speed_thresh": 0.25,
                    "prediction_horizon": 2.0,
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
            imgsz_arg,
            enable_tracking_arg,
            min_track_hits_arg,
            max_fps_arg,
            enable_prediction_arg,
            delayed_republish,
            yolo_node,
            bytetrack_node,
            fusion_node,
            predictor_node,
        ]
    )