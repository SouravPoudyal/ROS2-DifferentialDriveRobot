#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuRepublisher(Node):

    def __init__(self):
        super().__init__("imu_republisher_node")
        self.imu_pub = self.create_publisher(Imu, "imu_ekf", 10)
        self.imu_sub = self.create_subscription(Imu, "imu", self.imu_callback, 10)
        self.declare_parameter("frame_id", "imu_link")
        self.frame_id = self.get_parameter("frame_id").value
        self.calib_samples = []
        self.bias_z = 0.0
        self.calibrated = False

    def imu_callback(self, imu):
        if not self.calibrated:
            self.calib_samples.append(imu.angular_velocity.z)
            if len(self.calib_samples) >= 100:
                self.bias_z = sum(self.calib_samples) / len(self.calib_samples)
                self.calibrated = True
                self.get_logger().info(f"IMU Z-gyro bias calibrated: {self.bias_z:.6f} rad/s")
            return

        imu.header.frame_id = self.frame_id
        imu.angular_velocity.z -= self.bias_z

        for i in (0, 4, 8):
            imu.orientation_covariance[i] = 1e-4
            imu.linear_acceleration_covariance[i] = 1e-3

        imu.angular_velocity_covariance[0] = 1e-4
        imu.angular_velocity_covariance[4] = 1e-4
        imu.angular_velocity_covariance[8] = 0.01  # matches stddev=0.021 + bias

        self.imu_pub.publish(imu)


def main(args=None):
    rclpy.init(args=args)
    node = ImuRepublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()