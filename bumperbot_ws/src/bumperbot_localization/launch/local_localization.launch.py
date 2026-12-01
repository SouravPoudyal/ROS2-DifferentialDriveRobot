import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition

def generate_launch_description():

    use_sim_time = LaunchConfiguration("use_sim_time")
    odom_topic = LaunchConfiguration("odom_topic")
    use_ekf_tf = LaunchConfiguration("use_ekf_tf")

    use_sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="true")
    odom_topic_arg = DeclareLaunchArgument("odom_topic",
                                       default_value="bumperbot_controller/odom_noisy")

    use_ekf_tf_arg = DeclareLaunchArgument("use_ekf_tf", default_value="false")

    base_frame = PythonExpression([
    "'base_footprint' if '", use_ekf_tf, "'.lower() == 'true' else 'base_footprint_ekf'"
    ])
    imu_frame = PythonExpression([
        "'imu_link' if '", use_ekf_tf, "'.lower() == 'true' else 'imu_link_ekf'"
    ])

    static_transform_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", "0", "--y", "0","--z", "0.103",
                   "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                   "--frame-id", "base_footprint_ekf",
                   "--child-frame-id", "imu_link_ekf"],
        condition=UnlessCondition(use_ekf_tf),
    )

    robot_localization = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.join(get_package_share_directory("bumperbot_localization"), "config", "ekf.yaml"),
                {"use_sim_time": use_sim_time,
                 "odom0": "bumperbot_controller/odom_ekf",
                 "base_link_frame": base_frame,
                 },
        ],
    )
    imu_republisher_py = Node(
        package="bumperbot_localization",
        executable="imu_republisher.py",
        parameters=[{"use_sim_time": use_sim_time,
                     "frame_id": imu_frame,
                     }],
    )

    odom_republisher = Node(
            package="bumperbot_localization",
            executable="odom_republisher.py",
            parameters=[{
                "use_sim_time": use_sim_time,
                "input_topic": odom_topic,
                "output_topic": "bumperbot_controller/odom_ekf",
                "child_frame_id": base_frame,
            }],
            output="screen",
        )

    return LaunchDescription([
        use_sim_time_arg,
        odom_topic_arg,
        use_ekf_tf_arg,
        static_transform_publisher,
        robot_localization,
        imu_republisher_py,
        odom_republisher,

    ])
