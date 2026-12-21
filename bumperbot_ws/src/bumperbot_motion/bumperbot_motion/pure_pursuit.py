#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Path
from tf2_ros import Buffer, TransformException, TransformListener
from tf_transformations import (
    concatenate_matrices,
    inverse_matrix,
    quaternion_from_matrix,
    quaternion_matrix,
)


class PurePursuit(Node):
    def __init__(self):
        super().__init__("pure_pursuit_motion_planner_node")

        # TF buffer and listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Parameters
        self.declare_parameter("path_topic", "/a_star/path")
        self.declare_parameter("look_ahead_distance", 0.45)
        self.declare_parameter("max_linear_velocity", 0.3)
        self.declare_parameter("min_linear_velocity", 0.1)
        self.declare_parameter("max_angular_velocity", 1.0)
        self.declare_parameter("goal_tolerance", 0.12)
        self.declare_parameter("regulated_curvature_threshold", 1.0)
        self.declare_parameter("rotate_to_heading_angle", 0.55)  # ~31 deg

        path_topic = self.get_parameter("path_topic").value
        self.look_ahead_distance = self.get_parameter("look_ahead_distance").value
        self.max_linear_velocity = self.get_parameter("max_linear_velocity").value
        self.min_linear_velocity = self.get_parameter("min_linear_velocity").value
        self.max_angular_velocity = self.get_parameter("max_angular_velocity").value
        self.goal_tolerance = self.get_parameter("goal_tolerance").value
        self.regulated_curvature_threshold = self.get_parameter(
            "regulated_curvature_threshold"
        ).value
        self.rotate_to_heading_angle = self.get_parameter(
            "rotate_to_heading_angle"
        ).value

        # Match TRANSIENT_LOCAL QoS from a_star_planner / dijkstra_planner
        path_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # Subscribers and publishers
        self.path_sub = self.create_subscription(
            Path, path_topic, self.path_callback, path_qos
        )
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.carrot_pose_pub = self.create_publisher(
            PoseStamped, "/pure_pursuit/carrot", 10
        )

        # Control loop (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.global_plan = None
        self.is_rotating = False

        self.get_logger().info(
            f"PurePursuit initialized (path_topic='{path_topic}', "
            f"look_ahead={self.look_ahead_distance:.2f}m, v_max={self.max_linear_velocity:.2f}m/s)"
        )

    def path_callback(self, path: Path):
        if not path.poses:
            self.global_plan = None
            self.publish_stop()
            return
        self.global_plan = path

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if not self.global_plan or not self.global_plan.poses:
            return

        plan_frame = self.global_plan.header.frame_id or "map"

        # Lookup robot pose directly in the plan's frame (tracks live AMCL/SLAM updates)
        try:
            robot_tf_msg = self.tf_buffer.lookup_transform(
                plan_frame, "base_footprint", rclpy.time.Time()
            )
        except TransformException as ex:
            self.get_logger().warn(f"Could not transform {plan_frame} -> base_footprint: {ex}")
            return

        robot_pose = PoseStamped()
        robot_pose.header.frame_id = plan_frame
        robot_pose.header.stamp = self.get_clock().now().to_msg()
        robot_pose.pose.position.x = robot_tf_msg.transform.translation.x
        robot_pose.pose.position.y = robot_tf_msg.transform.translation.y
        robot_pose.pose.orientation = robot_tf_msg.transform.rotation

        # Check distance to final goal waypoint
        goal_pose = self.global_plan.poses[-1]
        goal_dx = goal_pose.pose.position.x - robot_pose.pose.position.x
        goal_dy = goal_pose.pose.position.y - robot_pose.pose.position.y
        goal_distance = math.hypot(goal_dx, goal_dy)

        if goal_distance <= self.goal_tolerance:
            self.get_logger().info("Goal Reached!")
            self.publish_stop()
            self.global_plan.poses.clear()
            return

        # Select look-ahead carrot point and publish for RViz2
        carrot_pose = self.get_carrot_pose(robot_pose)
        carrot_pose.header.frame_id = plan_frame
        carrot_pose.header.stamp = robot_pose.header.stamp
        self.carrot_pose_pub.publish(carrot_pose)

        # Express carrot pose in base_footprint frame
        robot_mat = self.pose_to_matrix(robot_pose.pose)
        carrot_mat = self.pose_to_matrix(carrot_pose.pose)
        carrot_in_robot_mat = concatenate_matrices(inverse_matrix(robot_mat), carrot_mat)

        carrot_robot_pose = Pose()
        carrot_robot_pose.position.x = carrot_in_robot_mat[0][3]
        carrot_robot_pose.position.y = carrot_in_robot_mat[1][3]
        carrot_robot_pose.position.z = carrot_in_robot_mat[2][3]
        q = quaternion_from_matrix(carrot_in_robot_mat)
        carrot_robot_pose.orientation.x = q[0]
        carrot_robot_pose.orientation.y = q[1]
        carrot_robot_pose.orientation.z = q[2]
        carrot_robot_pose.orientation.w = q[3]

        heading_error = math.atan2(
            carrot_robot_pose.position.y, carrot_robot_pose.position.x
        )

        cmd_vel = Twist()

        # Rotate in place with hysteresis (enter > ~31 deg, exit < ~14 deg)
        if abs(heading_error) > self.rotate_to_heading_angle:
            self.is_rotating = True
        elif abs(heading_error) < 0.25:
            self.is_rotating = False

        if self.is_rotating:
            cmd_vel.linear.x = 0.0
            cmd_vel.angular.z = math.copysign(
                min(self.max_angular_velocity, max(0.35, abs(heading_error))),
                heading_error,
            )
        else:
            curvature = self.get_curvature(carrot_robot_pose)
            v = self.max_linear_velocity

            # Regulated Pure Pursuit: slow down proportionally on tight curves
            if abs(curvature) > self.regulated_curvature_threshold:
                v = max(
                    self.min_linear_velocity,
                    v * (self.regulated_curvature_threshold / abs(curvature)),
                )

            # Gentle approach slowdown near the final goal
            if goal_distance < self.look_ahead_distance:
                v = max(
                    self.min_linear_velocity,
                    v * (goal_distance / self.look_ahead_distance),
                )

            w = v * curvature
            w = max(-self.max_angular_velocity, min(self.max_angular_velocity, w))

            cmd_vel.linear.x = v
            cmd_vel.angular.z = w

        self.cmd_pub.publish(cmd_vel)

    def get_carrot_pose(self, robot_pose: PoseStamped) -> PoseStamped:
        carrot_pose = self.global_plan.poses[-1]
        for pose in reversed(self.global_plan.poses):
            dx = pose.pose.position.x - robot_pose.pose.position.x
            dy = pose.pose.position.y - robot_pose.pose.position.y
            if math.hypot(dx, dy) > self.look_ahead_distance:
                carrot_pose = pose
            else:
                break
        return carrot_pose

    def get_curvature(self, carrot_pose: Pose) -> float:
        dist_sq = carrot_pose.position.x ** 2 + carrot_pose.position.y ** 2
        if dist_sq > 0.001:
            return 2.0 * carrot_pose.position.y / dist_sq
        return 0.0

    @staticmethod
    def pose_to_matrix(pose: Pose):
        mat = quaternion_matrix(
            [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        )
        mat[0][3] = pose.position.x
        mat[1][3] = pose.position.y
        return mat


def main(args=None):
    rclpy.init(args=args)
    pure_pursuit_node = PurePursuit()
    try:
        rclpy.spin(pure_pursuit_node)
    except KeyboardInterrupt:
        pass
    finally:
        pure_pursuit_node.publish_stop()
        pure_pursuit_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()