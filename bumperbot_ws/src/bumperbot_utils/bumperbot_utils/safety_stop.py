#!/usr/bin/env python3
from enum import Enum
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from twist_mux_msgs.action import JoyTurbo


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

        self.decrease_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_decrease")
        self.increase_speed_client = ActionClient(self, JoyTurbo, "joy_turbo_increase")

        while not self.decrease_speed_client.wait_for_server(timeout_sec=1.0) and rclpy.ok():
            self.get_logger().warn("Action /joy_turbo_decrease not available, waiting...")
            time.sleep(1.0)

        while not self.increase_speed_client.wait_for_server(timeout_sec=1.0) and rclpy.ok():
            self.get_logger().warn("Action /joy_turbo_increase not available, waiting...")
            time.sleep(1.0)

        self.state = State.FREE
        self.prev_state = State.FREE
        self.is_speed_reduced = False

    def laser_callback(self, msg: LaserScan):
        self.state = State.FREE

        for range_value in msg.ranges:
            if math.isfinite(range_value) and msg.range_min <= range_value <= self.warning_distance:
                self.state = State.WARNING
                if range_value <= self.danger_distance:
                    self.state = State.DANGER
                    break

        if self.state != self.prev_state:
            is_safety_stop = Bool()
            if self.state == State.WARNING:
                is_safety_stop.data = False
                if not self.is_speed_reduced:
                    self.decrease_speed_client.send_goal_async(JoyTurbo.Goal())
                    self.is_speed_reduced = True
            elif self.state == State.DANGER:
                is_safety_stop.data = True
            elif self.state == State.FREE:
                is_safety_stop.data = False
                if self.is_speed_reduced:
                    self.increase_speed_client.send_goal_async(JoyTurbo.Goal())
                    self.is_speed_reduced = False

            self.prev_state = self.state
            self.safety_stop_pub.publish(is_safety_stop)


def main():
    rclpy.init()
    node = SafetyStop()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()