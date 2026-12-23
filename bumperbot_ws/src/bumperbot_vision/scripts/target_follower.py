#!/usr/bin/env python3
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3DArray
from rcl_interfaces.msg import ParameterDescriptor


class TargetFollower(Node):
    def __init__(self):
        super().__init__('target_follower')

        # Target selection: set target_id (e.g. '361') to lock immediately,
        # or leave '' with auto_lock=True to lock onto the first matching target_class.
        self.target_id = str(
            self.declare_parameter('target_id', '', ParameterDescriptor(dynamic_typing=True)).value
        ).strip()
        self.pinned_id = bool(self.target_id)
        self.target_class = str(self.declare_parameter('target_class', 'person').value).strip()
        self.auto_lock = bool(self.declare_parameter('auto_lock', True).value)

        # Camera & control parameters
        self.cx_optical = float(self.declare_parameter('cx_optical', 322.8).value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_footprint').value)
        self.standoff_dist = float(self.declare_parameter('standoff_dist', 1.0).value)
        self.dist_deadband = float(self.declare_parameter('dist_deadband', 0.12).value)
        self.px_deadband = float(self.declare_parameter('px_deadband', 15.0).value)

        self.kp_ang = float(self.declare_parameter('kp_ang', 0.0028).value)
        self.kd_ang = float(self.declare_parameter('kd_ang', 0.00045).value)
        self.kp_lin = float(self.declare_parameter('kp_lin', 0.45).value)
        self.max_lin = float(self.declare_parameter('max_lin', 0.25).value)
        self.max_ang = float(self.declare_parameter('max_ang', 0.70).value)
        self.allow_reverse = bool(self.declare_parameter('allow_reverse', False).value)
        self.lost_timeout = float(self.declare_parameter('lost_timeout', 0.8).value)

        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self.relock_radius = float(self.declare_parameter('relock_radius', 1.2).value)
        self.relock_window = float(self.declare_parameter('relock_window', 6.0).value)

        self.last_map_pos = None   # (mx, my)
        self.last_map_t = 0.0

        # State
        self.prev_u = None
        self.prev_t = None
        self.du_dt_filt = 0.0
        self.latest_u = None
        self.latest_2d_t = 0.0
        self.latest_dist = None
        self.latest_3d_t = 0.0
        self.stopped_sent = True

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.sub_2d = self.create_subscription(
            Detection2DArray, '/vision/detections_2d', self.cb_2d, 10
        )
        self.sub_3d = self.create_subscription(
            Detection3DArray, '/vision/detections_3d', self.cb_3d, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info(
            f'TargetFollower ready | target_id="{self.target_id}" '
            f'target_class="{self.target_class}" standoff={self.standoff_dist:.2f}m '
            f'cx={self.cx_optical:.1f}px'
        )
    def _to_frame(self, px, py, pz, src_frame: str, dst_frame: str):
        if src_frame == dst_frame:
            return px, py
        tf = self.tf_buffer.lookup_transform(
            dst_frame, src_frame, rclpy.time.Time(), timeout=Duration(seconds=0.05)
        )
        pt = PointStamped()
        pt.header.frame_id = src_frame
        pt.point.x, pt.point.y, pt.point.z = px, py, pz
        out = do_transform_point(pt, tf)
        return out.point.x, out.point.y

    def _select_2d_target(self, msg: Detection2DArray):
        if self.target_id:
            for det in msg.detections:
                if det.id == self.target_id:
                    return det
            return None

        if not self.auto_lock:
            return None

        # Auto-lock onto the largest matching class box (closest in image)
        best = None
        best_area = 0.0
        for det in msg.detections:
            if not det.id or not det.results:
                continue
            cls_id = det.results[0].hypothesis.class_id
            if self.target_class and cls_id != self.target_class:
                continue
            area = det.bbox.size_x * det.bbox.size_y
            if area > best_area:
                best_area = area
                best = det

        if best is not None:
            self.target_id = best.id
            self.get_logger().info(f'Auto-locked onto ID:{self.target_id} ({self.target_class})')
        return best

    def cb_2d(self, msg: Detection2DArray):
        det = self._select_2d_target(msg)
        if det is None:
            return

        now = time.monotonic()
        u = float(det.bbox.center.position.x)

        if self.prev_u is not None and self.prev_t is not None:
            dt = now - self.prev_t
            if 0.02 < dt < 0.5:
                raw_du_dt = (u - self.prev_u) / dt
                # EMA smoothing to suppress 1-pixel jitter
                self.du_dt_filt = 0.35 * raw_du_dt + 0.65 * self.du_dt_filt

        self.prev_u = u
        self.prev_t = now
        self.latest_u = u
        self.latest_2d_t = now

    def cb_3d(self, msg: Detection3DArray):
        if not self.target_id:
            return

        now = time.monotonic()
        src_frame = msg.header.frame_id or self.base_frame

        # 1. Normal path: find our active target_id
        for det in msg.detections:
            if det.id != self.target_id:
                continue
            px, py, pz = (
                det.bbox.center.position.x,
                det.bbox.center.position.y,
                det.bbox.center.position.z,
            )
            try:
                bx, by = self._to_frame(px, py, pz, src_frame, self.base_frame)
                self.latest_dist = math.hypot(bx, by)
                self.latest_3d_t = now

                mx, my = self._to_frame(px, py, pz, src_frame, self.map_frame)
                self.last_map_pos = (mx, my)
                self.last_map_t = now
            except TransformException as ex:
                self.get_logger().warn(
                    f'TF error while tracking ID:{self.target_id}: {ex}',
                    throttle_duration_sec=2.0,
                )
            return

        # 2. Re-lock path: active ID not in frame, check saved map anchor
        if self.last_map_pos is None:
            self.get_logger().warn(
                f'Cannot re-lock ID:{self.target_id}: no map anchor saved yet',
                throttle_duration_sec=2.0,
            )
            return

        dt_2d = now - self.latest_2d_t
        dt_map = now - self.last_map_t
        if dt_2d <= 1.0:
            return
        if dt_map > self.relock_window:
            self.get_logger().info(
                f'Map anchor expired ({dt_map:.1f}s > {self.relock_window:.1f}s) -> clearing anchor'
            )
            self.last_map_pos = None
            if not self.pinned_id:
                self.get_logger().info(f'Releasing auto-lock ID:{self.target_id} -> searching')
                self.target_id = ''
                self.prev_u = None
                self.prev_t = None
                self.latest_u = None
                self.latest_dist = None
            return

        best_id, best_dist = None, self.relock_radius
        closest_seen = float('inf')
        for det in msg.detections:
            if not det.id or not det.results:
                continue
            cls_id = det.results[0].hypothesis.class_id
            if self.target_class and cls_id != self.target_class:
                continue
            try:
                mx, my = self._to_frame(
                    det.bbox.center.position.x,
                    det.bbox.center.position.y,
                    det.bbox.center.position.z,
                    src_frame,
                    self.map_frame,
                )
            except TransformException as ex:
                self.get_logger().warn(f'TF error: {ex}', throttle_duration_sec=2.0)
                continue

            d = math.hypot(mx - self.last_map_pos[0], my - self.last_map_pos[1])
            closest_seen = min(closest_seen, d)
            if d < best_dist:
                best_dist = d
                best_id = det.id

        if best_id is not None:
            self.get_logger().info(
                f'3D map re-lock: ID:{self.target_id} -> ID:{best_id} '
                f'(dist={best_dist:.2f}m)'
            )
            self.target_id = best_id
            self.prev_u = None
            self.prev_t = None
            self.du_dt_filt = 0.0
        elif closest_seen < float('inf'):
            self.get_logger().info(
                f'Re-lock skipped: closest {self.target_class} is {closest_seen:.2f}m '
                f'(> {self.relock_radius:.2f}m)',
                throttle_duration_sec=1.0,
            )
    def control_loop(self):
        now = time.monotonic()
        if (
            not self.target_id
            or self.latest_u is None
            or (now - self.latest_2d_t) > self.lost_timeout
        ):
            if not self.stopped_sent:
                self.cmd_pub.publish(Twist())
                self.stopped_sent = True
                self.du_dt_filt = 0.0
                self.get_logger().info(f'Target ID:{self.target_id} lost -> STOP')
            return

        # 1. PD angular steering
        err_u = self.cx_optical - self.latest_u
        if abs(err_u) < self.px_deadband:
            wz = 0.0
        else:
            wz = self.kp_ang * err_u - self.kd_ang * self.du_dt_filt
            wz = max(-self.max_ang, min(self.max_ang, wz))

        # 2. Standoff linear velocity (only if 3D range is fresh)
        vx = 0.0
        if self.latest_dist is not None and (now - self.latest_3d_t) <= self.lost_timeout:
            err_d = self.latest_dist - self.standoff_dist
            if abs(err_d) >= self.dist_deadband:
                turn_scale = max(0.0, 1.0 - abs(err_u) / 240.0)
                vx = self.kp_lin * err_d * turn_scale
                v_min = -0.12 if self.allow_reverse else 0.0
                vx = max(v_min, min(self.max_lin, vx))

        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.angular.z = float(wz)
        self.cmd_pub.publish(cmd)
        self.stopped_sent = False


def main(args=None):
    rclpy.init(args=args)
    node = TargetFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()