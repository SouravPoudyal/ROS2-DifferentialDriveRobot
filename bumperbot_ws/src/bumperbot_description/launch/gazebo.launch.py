import os
from os import pathsep
from pathlib import Path
from ament_index_python import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():

    bumperbot_description_dir = get_package_share_directory('bumperbot_description')

    ros_distro = os.environ['ROS_DISTRO']

    is_ignition = ros_distro == 'humble'

    model_arg = DeclareLaunchArgument(
        'model',
        default_value=os.path.join(
            bumperbot_description_dir, 'urdf', 'bumperbot.urdf.xacro'),
        description='Absolute path to robot urdf file'
    )

    world_name_arg = DeclareLaunchArgument(name="world_name", default_value="empty")

    world_path = PathJoinSubstitution([
        bumperbot_description_dir,
        "worlds",
        PythonExpression(expression=["'", LaunchConfiguration("world_name"), "'", " + '.world'"])

    ])

    model_path = str(Path(bumperbot_description_dir).parent.resolve())
    model_path += pathsep + os.path.join(bumperbot_description_dir, "models") 

    resource_env = SetEnvironmentVariable(
        name='IGN_GAZEBO_RESOURCE_PATH' if is_ignition else 'GAZEBO_RESOURCE_PATH',
        value=model_path
    )
    ign_plugin_env = SetEnvironmentVariable(
        name='IGN_GAZEBO_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/humble/lib'
    )
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str
    )
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, "use_sim_time": True}],
        output='screen',
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                "gz_args": PythonExpression(["'", world_path, " -v 4 -r'"])
                }.items()
        )
    
    odom_msg = "ignition.msgs.Odometry" if is_ignition else "gz.msgs.Odometry"
    clock_msg = "ignition.msgs.Clock" if is_ignition else "gz.msgs.Clock"
    imu_msg = "ignition.msgs.IMU" if is_ignition else "gz.msgs.IMU"
    laser_msg = "ignition.msgs.LaserScan" if is_ignition else "gz.msgs.LaserScan"
    image_msg = 'ignition.msgs.Image' if is_ignition else 'gz.msgs.Image'
    camera_info_msg = 'ignition.msgs.CameraInfo' if is_ignition else 'gz.msgs.CameraInfo'

    gz_ros2_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[f'/clock@rosgraph_msgs/msg/Clock[{clock_msg}',
                   f'/imu@sensor_msgs/msg/Imu[{imu_msg}',
                   f'/model/bumperbot/odometry@nav_msgs/msg/Odometry[{odom_msg}',
                   f'/scan@sensor_msgs/msg/LaserScan[{laser_msg}',
                   f'/camera/image_raw@sensor_msgs/msg/Image[{image_msg}',
                   f'/camera/camera_info@sensor_msgs/msg/CameraInfo[{camera_info_msg}',
                   ],
        output='screen'
    )

    gz_spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'bumperbot', '-topic', 'robot_description', '-z', '0.05'],
        output='screen'
    )

    return LaunchDescription([
        model_arg,
        world_name_arg,
        resource_env,
        ign_plugin_env,
        robot_state_publisher_node,
        gazebo,
        gz_ros2_bridge,
        gz_spawn_entity
    ])