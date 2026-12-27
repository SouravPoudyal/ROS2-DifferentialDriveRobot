#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Joy, LaserScan
from std_srvs.srv import Empty


class LidarManager(Node):
    def __init__(self):
        super().__init__("lidar_manager")

        self.declare_parameter("initial_map_duration", 15.0)
        self.declare_parameter("idle_timeout", 10.0)
        self.declare_parameter("spinup_delay", 2.5)
        self.declare_parameter("vel_threshold", 0.01)
        self.declare_parameter("joy_deadzone", 0.05)
        self.declare_parameter("goal_topic", "/goal_pose")
        self.declare_parameter("joy_topic", "/joy")
        self.declare_parameter(
            "vel_topics",
            [
                "/cmd_vel",
                "/joy_vel",
                "/key_vel",
                "/bumperbot_controller/cmd_vel",
                "/bumperbot_controller/cmd_vel_unstamped",
            ],
        )
        self.declare_parameter(
            "nav2_status_topics",
            [
                "/navigate_to_pose/_action/status",
                "/navigate_through_poses/_action/status",
            ],
        )

        self.initial_map_duration = float(
            self.get_parameter("initial_map_duration").value
        )
        self.idle_timeout = float(self.get_parameter("idle_timeout").value)
        self.spinup_delay = float(self.get_parameter("spinup_delay").value)
        self.vel_threshold = float(self.get_parameter("vel_threshold").value)
        self.joy_deadzone = float(self.get_parameter("joy_deadzone").value)
        goal_topic = self.get_parameter("goal_topic").value
        joy_topic = self.get_parameter("joy_topic").value
        vel_topics = self.get_parameter("vel_topics").value
        nav2_status_topics = self.get_parameter("nav2_status_topics").value

        now = self.get_clock().now()
        self.motor_running = True
        self.allow_scans = True
        self.pending_request = False
        self.nav2_active = False
        self.startup_time = now
        self.last_activity_time = now
        self.scan_ready_ns = now.nanoseconds + int(self.spinup_delay * 1e9)

        self.start_client = self.create_client(Empty, "/start_motor")
        self.stop_client = self.create_client(Empty, "/stop_motor")

        # Gate /scan_raw -> /scan so spin-up and coast-down scans never reach SLAM
        self.scan_pub = self.create_publisher(
            LaserScan,
            "/scan",
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self.create_subscription(
            LaserScan, "/scan_raw", self.scan_cb, qos_profile_sensor_data
        )

        self.create_subscription(PoseStamped, goal_topic, self.goal_cb, 10)
        self.create_subscription(Joy, joy_topic, self.joy_cb, 10)
        self.vel_subs = [
            self.create_subscription(Twist, topic, self.vel_cb, 10)
            for topic in vel_topics
        ]
        self.nav2_subs = [
            self.create_subscription(
                GoalStatusArray, topic, self.nav2_status_cb, 10
            )
            for topic in nav2_status_topics
        ]

        self.create_timer(1.0, self.check_idle)
        self.get_logger().info(
            f"LidarManager active (initial_map={self.initial_map_duration:.1f}s, "
            f"idle_timeout={self.idle_timeout:.1f}s, spinup_delay={self.spinup_delay:.1f}s)"
        )

    def scan_cb(self, msg: LaserScan):
        if not self.allow_scans or not self.motor_running or self.pending_request:
            return
        if self.get_clock().now().nanoseconds < self.scan_ready_ns:
            return
        self.scan_pub.publish(msg)

    def _wake_up(self, reason: str):
        self.last_activity_time = self.get_clock().now()
        if not self.motor_running and not self.pending_request:
            self._call_motor_service(self.start_client, True, reason)

    def goal_cb(self, _msg: PoseStamped):
        self._wake_up("goal pose received")

    def nav2_status_cb(self, msg: GoalStatusArray):
        active_states = (
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
        )
        self.nav2_active = any(s.status in active_states for s in msg.status_list)
        if self.nav2_active:
            self._wake_up("Nav2 goal active")

    def joy_cb(self, msg: Joy):
        active_axis = any(abs(a) > self.joy_deadzone for a in msg.axes)
        active_button = any(b != 0 for b in msg.buttons)
        if active_axis or active_button:
            self._wake_up("joystick active")

    def vel_cb(self, msg: Twist):
        if (
            abs(msg.linear.x) > self.vel_threshold
            or abs(msg.angular.z) > self.vel_threshold
        ):
            self._wake_up("motion commanded")

    def check_idle(self):
        if not self.motor_running or self.pending_request:
            return

        if self.nav2_active:
            self.last_activity_time = self.get_clock().now()
            return

        now = self.get_clock().now()
        since_startup = (now - self.startup_time).nanoseconds * 1e-9
        if since_startup < self.initial_map_duration:
            return

        elapsed = (now - self.last_activity_time).nanoseconds * 1e-9
        if elapsed >= self.idle_timeout:
            self._call_motor_service(
                self.stop_client, False, f"idle for {elapsed:.1f}s"
            )

    def _call_motor_service(self, client, target_state: bool, reason: str):
        if not client.service_is_ready():
            self.get_logger().warn(
                f"Service '{client.srv_name}' not ready yet; skipping ({reason})"
            )
            return

        if not target_state:
            self.allow_scans = False
        self.pending_request = True
        action = "Starting" if target_state else "Stopping"
        self.get_logger().info(f"{action} LiDAR motor ({reason})")

        future = client.call_async(Empty.Request())
        future.add_done_callback(
            lambda f: self._on_service_done(f, target_state)
        )

    def _on_service_done(self, future, target_state: bool):
        self.pending_request = False
        try:
            future.result()
            self.motor_running = target_state
            if target_state:
                self.scan_ready_ns = self.get_clock().now().nanoseconds + int(
                    self.spinup_delay * 1e9
                )
                self.allow_scans = True
        except Exception as exc:
            self.allow_scans = self.motor_running
            self.get_logger().error(f"LiDAR motor service call failed: {exc}")


def main(args=None):
    rclpy.init(args=args)
    node = LidarManager()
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