import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    bt_xml = LaunchConfiguration("bt_xml")
    nav_pkg_dir = get_package_share_directory("bumperbot_navigation")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock if true, system clock if false",
    )

    bt_xml_arg = DeclareLaunchArgument(
        "bt_xml",
        default_value="simple_navigation_w_replanning_and_recovery_and_targetFollower.xml",
        description="Behavior Tree XML filename inside bumperbot_navigation/behaviour_tree/",
    )

    bt_xml_path = PathJoinSubstitution([nav_pkg_dir, "behaviour_tree", bt_xml])

    def configured_yaml(filename, extra_rewrites=None):
        rewrites = {"use_sim_time": use_sim_time}
        if extra_rewrites:
            rewrites.update(extra_rewrites)
        return RewrittenYaml(
            source_file=os.path.join(nav_pkg_dir, "config", filename),
            param_rewrites=rewrites,
            convert_types=True,
        )

    lifecycle_nodes = [
        "controller_server",
        "smoother_server",
        "planner_server",
        "behavior_server",
        "bt_navigator",
    ]

    nav2_controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[configured_yaml("controller_server.yaml")],
    )

    nav2_smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        output="screen",
        parameters=[configured_yaml("smoother_server.yaml")],
    )

    nav2_planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[configured_yaml("planner_server.yaml")],
    )

    nav2_behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[configured_yaml("behavior_server.yaml")],
    )

    nav2_bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[
            configured_yaml("bt_navigator.yaml"),
            {"default_nav_to_pose_bt_xml": bt_xml_path},
        ],
    )

    nav2_lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {"node_names": lifecycle_nodes},
            {"use_sim_time": use_sim_time},
            {"autostart": True},
        ],
    )
    target_follower_action_server = Node(
            package="bumperbot_vision",
            executable="target_follower_action_server",
            name="target_follower_action_server",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
        )

    return LaunchDescription([
        use_sim_time_arg,
        bt_xml_arg,
        nav2_controller_server,
        nav2_smoother_server,
        nav2_planner_server,
        nav2_behavior_server,
        nav2_bt_navigator,
        target_follower_action_server,
        nav2_lifecycle_manager,
    ])