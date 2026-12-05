#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class OdomRepublisher(Node):
    def __init__(self):
        super().__init__("odom_republisher_node")
        self.declare_parameter("input_topic", "bumperbot_controller/odom")
        self.declare_parameter("output_topic", "bumperbot_controller/odom_ekf")
        self.declare_parameter("child_frame_id", "base_footprint")

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.child_frame_id = self.get_parameter("child_frame_id").value

        self.odom_pub = self.create_publisher(Odometry, output_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, input_topic, self.odom_callback, 10
        )

    def odom_callback(self, msg: Odometry):
        msg.child_frame_id = self.child_frame_id

        # Gate yaw-rate covariance by motion:
        # tight when parked (stops gyro drift), loose when moving (lets IMU reject wheel slip/bias)
        moving = abs(msg.twist.twist.linear.x) > 0.01 or abs(msg.twist.twist.angular.z) > 0.01
        msg.twist.covariance[35] = 0.3 if moving else 0.001

        self.odom_pub.publish(msg)


def main():
    rclpy.init()
    node = OdomRepublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()