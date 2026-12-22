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
        self.window_size = int(self.declare_parameter('window_size', 8).value)
        self.min_samples = int(self.declare_parameter('min_samples', 3).value)
        self.moving_speed_thresh = float(self.declare_parameter('moving_speed_thresh', 0.25).value)
        self.max_step_speed = float(self.declare_parameter('max_step_speed', 1.8).value)
        self.max_valid_speed = float(self.declare_parameter('max_valid_speed', 2.5).value)
        self.confirm_frames = int(self.declare_parameter('confirm_frames', 3).value)
        self.marker_lifetime = float(self.declare_parameter('marker_lifetime', 0.6).value)
        self.prediction_horizon = float(self.declare_parameter('prediction_horizon', 2.0).value)
        self.prediction_step = float(self.declare_parameter('prediction_step', 0.4).value)
        self.track_timeout = float(self.declare_parameter('track_timeout', 2.0).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # track_id -> deque of (t_sec, x_map, y_map, label)
        self.history = defaultdict(lambda: deque(maxlen=self.window_size))
        self.trail_history = defaultdict(lambda: deque(maxlen=50))  # ~5s at 10 Hz
        self.trail_min_dist = 0.03  # meters; avoids stacking vertices when stationary
        self.moving_streak = defaultdict(int)
        self.is_moving = defaultdict(bool)
        self.reject_streak = defaultdict(int)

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
            f'(v_thresh={self.moving_speed_thresh:.2f} m/s, confirm={self.confirm_frames}, '
            f'max_step={self.max_step_speed:.1f} m/s, horizon={self.prediction_horizon:.1f} s)'
        )

    def make_trail_marker(self, tid: str, mid: int, is_moving: bool, stamp) -> Marker:
        m = Marker()
        m.header.frame_id = self.map_frame
        m.header.stamp = stamp
        m.ns = 'dyn_trail'
        m.id = mid
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.035  # 3.5 cm line width
        m.lifetime = Duration(seconds=2.0).to_msg()

        # Orange for MOVING tracks, cyan for STATIC (useful for turn-lag checks)
        if is_moving:
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.45, 0.0, 0.95
        else:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.85, 0.95, 0.65

        for x, y in self.trail_history[tid]:
            m.points.append(Point(x=float(x), y=float(y), z=0.08))
        return m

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
        # Median of pairwise velocities across the window to suppress single-frame outliers
        vxs, vys = [], []
        n = len(samples)
        for i in range(n - 1):
            t0, x0, y0, _ = samples[i]
            for j in range(i + 1, n):
                t1, x1, y1, _ = samples[j]
                dt = t1 - t0
                if dt < 0.15:
                    continue
                vxs.append((x1 - x0) / dt)
                vys.append((y1 - y0) / dt)

        if not vxs:
            return 0.0, 0.0

        vxs.sort()
        vys.sort()
        mid = len(vxs) // 2
        vx, vy = vxs[mid], vys[mid]
        if math.hypot(vx, vy) > self.max_valid_speed:
            return 0.0, 0.0
        return vx, vy

    def _marker_id(self, tid: str) -> int:
        if tid.isdigit():
            return int(tid)
        return abs(hash(tid)) % 100000

    def det_cb(self, msg: Detection3DArray):
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now_sec == 0.0:
            now_sec = self.get_clock().now().nanoseconds * 1e-9

        src_frame = msg.header.frame_id or self.map_frame
        lifetime_msg = Duration(seconds=self.marker_lifetime).to_msg()
        markers = MarkerArray()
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

            samples = self.history[tid]
            if samples:
                t_prev, x_prev, y_prev, _ = samples[-1]
                dt_step = now_sec - t_prev
                if dt_step <= 1e-3:
                    continue
                step_speed = math.hypot(mx - x_prev, my - y_prev) / dt_step
                if step_speed > self.max_step_speed:
                    self.reject_streak[tid] += 1
                    # Re-anchor if the jump persists (real relocation rather than 1-frame LiDAR spike)
                    if self.reject_streak[tid] < 3:
                        continue
                    samples.clear()
                    self.trail_history[tid].clear()
                    self.moving_streak[tid] = 0
                    self.is_moving[tid] = False
                    self.reject_streak[tid] = 0
                else:
                    self.reject_streak[tid] = 0

            samples.append((now_sec, mx, my, label))

            # Append to 3D trail history (post step-jump filter)
            trail = self.trail_history[tid]
            if not trail or ((mx - trail[-1][0]) ** 2 + (my - trail[-1][1]) ** 2) >= self.trail_min_dist ** 2:
                trail.append((mx, my))

            if len(samples) < self.min_samples:
                continue

            vx, vy = self._estimate_velocity(samples)
            speed = math.hypot(vx, vy)

            # Consecutive-frame hysteresis
            if speed >= self.moving_speed_thresh:
                self.moving_streak[tid] = min(self.confirm_frames + 1, self.moving_streak[tid] + 1)
            else:
                self.moving_streak[tid] = max(0, self.moving_streak[tid] - 1)

            was_moving = self.is_moving[tid]
            if self.moving_streak[tid] >= self.confirm_frames:
                self.is_moving[tid] = True
            elif self.moving_streak[tid] == 0:
                self.is_moving[tid] = False
            moving = self.is_moving[tid]

            # 1. Text status marker in map frame
            mid = self._marker_id(tid)
            txt = Marker()
            txt.header.frame_id = self.map_frame
            txt.header.stamp = msg.header.stamp
            txt.ns = 'dyn_status'
            txt.id = mid
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.lifetime = lifetime_msg
            txt.pose.position.x = mx
            txt.pose.position.y = my
            txt.pose.position.z = 0.65
            txt.scale.z = 0.14
            if moving:
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 0.2, 0.2, 1.0
                txt.text = f'[#{tid}] {label} MOVING ({speed:.2f} m/s)'
            else:
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.3, 0.9, 0.3, 0.85
                txt.text = f'[#{tid}] {label} STATIC'
            markers.markers.append(txt)

            # 1b. 3D trajectory trail (LINE_STRIP) in map frame
            if len(self.trail_history[tid]) >= 2:
                markers.markers.append(
                    self.make_trail_marker(tid, mid, moving, msg.header.stamp)
                )

            if not moving:
                if was_moving:
                    # Clear the velocity arrow immediately on MOVING -> STATIC transition
                    del_arrow = Marker()
                    del_arrow.header = txt.header
                    del_arrow.ns = 'dyn_velocity'
                    del_arrow.id = mid
                    del_arrow.action = Marker.DELETE
                    markers.markers.append(del_arrow)
                continue

            # 2. Velocity arrow + predicted trajectory line in map frame
            arrow = Marker()
            arrow.header = txt.header
            arrow.ns = 'dyn_velocity'
            arrow.id = mid
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.lifetime = lifetime_msg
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
            tid for tid, dq in self.history.items()
            if not dq or (now_sec - dq[-1][0] > self.track_timeout)
        ]
        for tid in expired:
            del self.history[tid]
            self.trail_history.pop(tid, None)
            self.moving_streak.pop(tid, None)
            self.is_moving.pop(tid, None)
            self.reject_streak.pop(tid, None)

        if markers.markers:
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