#!/usr/bin/env python3
from enum import Enum
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from twist_mux_msgs.action import JoyTurbo
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Twist


class State(Enum):
    FREE = 0
    WARNING = 1
    DANGER = 2


class SafetyStop(Node):
    def __init__(self):
        super().__init__("safety_stop_node")

        self.declare_parameter("danger_distance", 0.22)
        self.declare_parameter("warning_distance", 0.40)
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("safety_stop_topic", "safety_stop")
        self.declare_parameter("vision_safety_stop_topic", "/vision/safety_stop")
        self.declare_parameter("vision_stop_timeout", 1.5)
        self.declare_parameter("fov_deg", 120.0)
        self.declare_parameter("forward_angle_deg", 180.0)
        self.declare_parameter("robot_half_width", 0.13)

        self.half_fov_rad = math.radians(
            self.get_parameter("fov_deg").get_parameter_value().double_value / 2.0
        )
        self.forward_angle_rad = math.radians(
            self.get_parameter("forward_angle_deg").get_parameter_value().double_value
        )
        self.robot_half_width = (
            self.get_parameter("robot_half_width").get_parameter_value().double_value
        )

        self.nav_linear_x = 0.0
        self.nav_angular_z = 0.0
        self.joy_linear_x = 0.0
        self.joy_angular_z = 0.0
        self.key_linear_x = 0.0
        self.key_angular_z = 0.0
        self.nav_vel_time = 0.0
        self.joy_vel_time = 0.0
        self.key_vel_time = 0.0
        self.vision_stop = False
        self.vision_stop_time = 0.0
        self.vision_stop_timeout = (
            self.get_parameter("vision_stop_timeout").get_parameter_value().double_value
        )

        self.create_subscription(Twist, "/cmd_vel", self.nav_vel_callback, 10)
        self.create_subscription(Twist, "/joy_vel", self.joy_vel_callback, 10)
        self.create_subscription(Twist, "/key_vel", self.key_vel_callback, 10)

        self.danger_distance = self.get_parameter("danger_distance").get_parameter_value().double_value
        self.warning_distance = self.get_parameter("warning_distance").get_parameter_value().double_value
        self.scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value
        self.safety_stop_topic = self.get_parameter("safety_stop_topic").get_parameter_value().string_value
        self.vision_safety_stop_topic = (
            self.get_parameter("vision_safety_stop_topic").get_parameter_value().string_value
        )

        self.laser_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.laser_callback,
            qos_profile_sensor_data,
        )
        self.vision_stop_sub = self.create_subscription(
            Bool,
            self.vision_safety_stop_topic,
            self.vision_stop_callback,
            10,
        )
        self.safety_stop_pub = self.create_publisher(Bool, self.safety_stop_topic, 10)
        self.zones_pub = self.create_publisher(MarkerArray, "zones", 10)

        self.decrease_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_decrease")
        self.increase_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_increase")

        self.state = State.FREE
        self.prev_state = State.FREE
        self.is_speed_reduced = False
        self.is_first_msg = True

        # Prepare RViz2 visualization markers for warning and danger zones
        self.zones = MarkerArray()

        warning_zone = Marker()
        warning_zone.id = 0
        warning_zone.action = Marker.ADD
        warning_zone.type = Marker.CYLINDER
        warning_zone.scale.x = self.warning_distance * 2.0
        warning_zone.scale.y = self.warning_distance * 2.0
        warning_zone.scale.z = 0.005
        warning_zone.pose.position.z = 0.0
        warning_zone.color.r = 1.0
        warning_zone.color.g = 0.984
        warning_zone.color.b = 0.0
        warning_zone.color.a = 0.3

        danger_zone = Marker()
        danger_zone.id = 1
        danger_zone.action = Marker.ADD
        danger_zone.type = Marker.CYLINDER
        danger_zone.scale.x = self.danger_distance * 2.0
        danger_zone.scale.y = self.danger_distance * 2.0
        danger_zone.scale.z = 0.005
        danger_zone.pose.position.z = 0.005  # Slight Z-offset prevents Z-fighting in RViz2
        danger_zone.color.r = 1.0
        danger_zone.color.g = 0.0
        danger_zone.color.b = 0.0
        danger_zone.color.a = 0.3

        self.zones.markers = [warning_zone, danger_zone]

    def nav_vel_callback(self, msg: Twist):
        self.nav_linear_x = msg.linear.x
        self.nav_angular_z = msg.angular.z
        self.nav_vel_time = self.get_clock().now().nanoseconds * 1e-9

    def joy_vel_callback(self, msg: Twist):
        self.joy_linear_x = msg.linear.x
        self.joy_angular_z = msg.angular.z
        self.joy_vel_time = self.get_clock().now().nanoseconds * 1e-9

    def key_vel_callback(self, msg: Twist):
        self.key_linear_x = msg.linear.x
        self.key_angular_z = msg.angular.z
        self.key_vel_time = self.get_clock().now().nanoseconds * 1e-9

    def vision_stop_callback(self, msg: Bool):
        self.vision_stop = msg.data
        self.vision_stop_time = self.get_clock().now().nanoseconds * 1e-9

    def laser_callback(self, msg: LaserScan):
        self.state = State.FREE

        for i, range_value in enumerate(msg.ranges):
            if not math.isfinite(range_value) or range_value < msg.range_min:
                continue

            angle = (msg.angle_min + i * msg.angle_increment) - self.forward_angle_rad
            angle = math.atan2(math.sin(angle), math.cos(angle))

            # Forward (x) and lateral (y) distance in robot base frame
            x = range_value * math.cos(angle)
            y = range_value * math.sin(angle)

            if x <= 0.0 or abs(y) > self.robot_half_width:
                continue

            if x <= self.warning_distance:
                self.state = State.WARNING
                if x <= self.danger_distance:
                    self.state = State.DANGER
                    break

        now = self.get_clock().now().nanoseconds * 1e-9

        # Promote to DANGER only if vision_stop is active AND fresh
        if self.vision_stop:
            vision_age = now - self.vision_stop_time
            if 0.0 <= vision_age < self.vision_stop_timeout:
                self.state = State.DANGER
            else:
                self.get_logger().warn(
                    f"Vision safety_stop timed out ({vision_age:.2f}s > {self.vision_stop_timeout:.2f}s); "
                    "clearing latched vision stop."
                )
                self.vision_stop = False

        is_safety_stop = Bool()
        # Only lock twist_mux when driving forward into a danger-zone obstacle;
        # allows rotating in place toward a new goal or reversing away.
        joy_moving = (now - self.joy_vel_time < 0.5) and (
            abs(self.joy_linear_x) > 0.01 or abs(self.joy_angular_z) > 0.01
        )
        key_moving = (now - self.key_vel_time < 0.5) and (
            abs(self.key_linear_x) > 0.01 or abs(self.key_angular_z) > 0.01
        )
        nav_active = (now - self.nav_vel_time) < 0.5

        if joy_moving:
            requesting_forward = self.joy_linear_x > 0.01
        elif key_moving:
            requesting_forward = self.key_linear_x > 0.01
        elif nav_active:
            # Allow turning away toward a new goal when angular velocity dominates
            turning_in_place = abs(self.nav_angular_z) > 0.20 and self.nav_linear_x < 0.12
            requesting_forward = (self.nav_linear_x > 0.01) and not turning_in_place
        else:
            requesting_forward = False

        is_safety_stop.data = (self.state == State.DANGER) and requesting_forward
        self.safety_stop_pub.publish(is_safety_stop)

        if self.state != self.prev_state:
            if self.state == State.WARNING:
                self.zones.markers[0].color.a = 0.9
                self.zones.markers[1].color.a = 0.3
                if not self.is_speed_reduced and self.decrease_speed_client.server_is_ready():
                    self.decrease_speed_client.send_goal_async(JoyTurbo.Goal())
                    self.is_speed_reduced = True
            elif self.state == State.DANGER:
                self.zones.markers[0].color.a = 0.9
                self.zones.markers[1].color.a = 0.9
            elif self.state == State.FREE:
                self.zones.markers[0].color.a = 0.3
                self.zones.markers[1].color.a = 0.3
                if self.is_speed_reduced and self.increase_speed_client.server_is_ready():
                    self.increase_speed_client.send_goal_async(JoyTurbo.Goal())
                    self.is_speed_reduced = False

            self.prev_state = self.state

        if self.is_first_msg:
            for zone in self.zones.markers:
                zone.header.frame_id = msg.header.frame_id
            self.is_first_msg = False

        for zone in self.zones.markers:
            zone.header.stamp = msg.header.stamp

        self.zones_pub.publish(self.zones)


def main():
    rclpy.init()
    node = SafetyStop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()