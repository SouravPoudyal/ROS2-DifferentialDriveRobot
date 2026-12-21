#!/usr/bin/env python3
import math
from collections import defaultdict, deque

import rclpy
from geometry_msgs.msg import Point, PointStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray


class DynamicObstaclePredictor(Node):
    def __init__(self):
        super().__init__('dynamic_obstacle_predictor')

        self.input_topic = self.declare_parameter('input_topic', '/vision/detections_3d').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.window_size = int(self.declare_parameter('window_size', 6).value)
        self.min_samples = int(self.declare_parameter('min_samples', 3).value)
        self.moving_speed_thresh = float(self.declare_parameter('moving_speed_thresh', 0.15).value)
        self.max_valid_speed = float(self.declare_parameter('max_valid_speed', 3.0).value)
        self.prediction_horizon = float(self.declare_parameter('prediction_horizon', 2.0).value)
        self.prediction_step = float(self.declare_parameter('prediction_step', 0.4).value)
        self.track_timeout = float(self.declare_parameter('track_timeout', 2.0).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # track_id -> deque of (t_sec, x_map, y_map, label)
        self.history = defaultdict(lambda: deque(maxlen=self.window_size))

        reliable_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)
        self.sub = self.create_subscription(
            Detection3DArray, self.input_topic, self.det_cb, 10
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/vision/dynamic_markers', 10)
        self.cloud_pub = self.create_publisher(
            PointCloud2, '/vision/predicted_obstacles', reliable_qos
        )

        self.get_logger().info(
            f'DynamicObstaclePredictor active: {self.input_topic} '
            f'(v_thresh={self.moving_speed_thresh:.2f} m/s, horizon={self.prediction_horizon:.1f} s)'
        )

    def _transform_xy(self, x: float, y: float, z: float, src_frame: str, dst_frame: str):
        if src_frame == dst_frame:
            return x, y, z
        tf = self.tf_buffer.lookup_transform(
            dst_frame, src_frame, rclpy.time.Time(), timeout=Duration(seconds=0.1)
        )
        pt = PointStamped()
        pt.header.frame_id = src_frame
        pt.point.x, pt.point.y, pt.point.z = x, y, z
        out = do_transform_point(pt, tf)
        return out.point.x, out.point.y, out.point.z

    def _estimate_velocity(self, samples):
        # Least-squares / endpoint velocity over the sliding window
        t0, x0, y0, _ = samples[0]
        t1, x1, y1, _ = samples[-1]
        dt = t1 - t0
        if dt < 0.08:
            return 0.0, 0.0
        vx = (x1 - x0) / dt
        vy = (y1 - y0) / dt
        speed = math.hypot(vx, vy)
        if speed > self.max_valid_speed:
            return 0.0, 0.0  # Reject LiDAR depth jumps
        return vx, vy

    def det_cb(self, msg: Detection3DArray):
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now_sec == 0.0:
            now_sec = self.get_clock().now().nanoseconds * 1e-9

        src_frame = msg.header.frame_id or self.map_frame
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)

        predicted_pts_base = []

        for idx, det in enumerate(msg.detections):
            tid = det.id if det.id else f'anon_{idx}'
            label = det.results[0].hypothesis.class_id if det.results else 'obj'
            px = det.bbox.center.position.x
            py = det.bbox.center.position.y
            pz = det.bbox.center.position.z

            try:
                mx, my, _ = self._transform_xy(px, py, pz, src_frame, self.map_frame)
            except TransformException:
                continue

            self.history[tid].append((now_sec, mx, my, label))
            samples = self.history[tid]
            if len(samples) < self.min_samples:
                continue

            vx, vy = self._estimate_velocity(samples)
            speed = math.hypot(vx, vy)
            is_moving = speed >= self.moving_speed_thresh

            # 1. Text status marker in map frame
            mid = abs(hash(tid)) % 100000
            txt = Marker()
            txt.header.frame_id = self.map_frame
            txt.header.stamp = msg.header.stamp
            txt.ns = 'dyn_status'
            txt.id = mid
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = mx
            txt.pose.position.y = my
            txt.pose.position.z = 0.65
            txt.scale.z = 0.14
            if is_moving:
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 0.2, 0.2, 1.0
                txt.text = f'[#{tid}] {label} MOVING ({speed:.2f} m/s)'
            else:
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.3, 0.9, 0.3, 0.85
                txt.text = f'[#{tid}] {label} STATIC'
            markers.markers.append(txt)

            if not is_moving:
                continue

            # 2. Velocity arrow + predicted trajectory line in map frame
            arrow = Marker()
            arrow.header = txt.header
            arrow.ns = 'dyn_velocity'
            arrow.id = mid
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.scale.x = 0.04
            arrow.scale.y = 0.08
            arrow.scale.z = 0.10
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.3, 0.0, 0.95
            arrow.points = [
                Point(x=mx, y=my, z=0.2),
                Point(x=mx + vx * self.prediction_horizon, y=my + vy * self.prediction_horizon, z=0.2),
            ]
            markers.markers.append(arrow)

            # 3. Extrapolate future points into base_footprint for Nav2 costmap
            steps = int(self.prediction_horizon / self.prediction_step)
            for s in range(1, steps + 1):
                dt = s * self.prediction_step
                fx, fy = mx + vx * dt, my + vy * dt
                try:
                    bx, by, _ = self._transform_xy(fx, fy, 0.1, self.map_frame, self.base_frame)
                    predicted_pts_base.append((bx, by, 0.1))
                except TransformException:
                    break

        # Prune expired tracks
        expired = [
            tid for tid, dq in self.history.items() if now_sec - dq[-1][0] > self.track_timeout
        ]
        for tid in expired:
            del self.history[tid]

        self.marker_pub.publish(markers)

        cloud_header = Header()
        cloud_header.stamp = msg.header.stamp
        cloud_header.frame_id = self.base_frame
        cloud_msg = point_cloud2.create_cloud_xyz32(cloud_header, predicted_pts_base)
        self.cloud_pub.publish(cloud_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DynamicObstaclePredictor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()