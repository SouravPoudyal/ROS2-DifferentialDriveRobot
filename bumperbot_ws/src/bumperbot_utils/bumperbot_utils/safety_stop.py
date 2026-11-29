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


class State(Enum):
    FREE = 0
    WARNING = 1
    DANGER = 2


class SafetyStop(Node):
    def __init__(self):
        super().__init__("safety_stop_node")

        self.declare_parameter("danger_distance", 0.45)
        self.declare_parameter("warning_distance", 0.8)
        self.declare_parameter("scan_topic", "scan")
        self.declare_parameter("safety_stop_topic", "safety_stop")

        self.danger_distance = self.get_parameter("danger_distance").get_parameter_value().double_value
        self.warning_distance = self.get_parameter("warning_distance").get_parameter_value().double_value
        self.scan_topic = self.get_parameter("scan_topic").get_parameter_value().string_value
        self.safety_stop_topic = self.get_parameter("safety_stop_topic").get_parameter_value().string_value

        self.laser_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.laser_callback,
            qos_profile_sensor_data,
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

    def laser_callback(self, msg: LaserScan):
        self.state = State.FREE

        for range_value in msg.ranges:
            if math.isfinite(range_value) and msg.range_min <= range_value <= self.warning_distance:
                self.state = State.WARNING
                if range_value <= self.danger_distance:
                    self.state = State.DANGER
                    break

        is_safety_stop = Bool()
        is_safety_stop.data = (self.state == State.DANGER)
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