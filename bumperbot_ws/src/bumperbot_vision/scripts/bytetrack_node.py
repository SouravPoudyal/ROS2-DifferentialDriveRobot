#!/usr/bin/env python3
import time
from collections import defaultdict, deque
from types import SimpleNamespace

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from ultralytics.trackers.byte_tracker import BYTETracker
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class _Detections:
    def __init__(self, xywh: np.ndarray, conf: np.ndarray, cls: np.ndarray):
        self.xywh = xywh
        self.conf = conf
        self.cls = cls

    def __len__(self):
        return len(self.conf)

    def __getitem__(self, idx):
        return _Detections(self.xywh[idx], self.conf[idx], self.cls[idx])


class ByteTrackNode(Node):
    def __init__(self):
        super().__init__('bytetrack_node')

        input_topic = self.declare_parameter('input_topic', '/vision/detections_raw').value
        output_topic = self.declare_parameter('output_topic', '/vision/detections_2d').value
        image_topic = self.declare_parameter('image_topic', '/camera/image_local').value
        self.publish_image = bool(self.declare_parameter('publish_image', True).value)
        self.trail_len = int(self.declare_parameter('trail_len', 30).value)
        self.min_track_hits = int(self.declare_parameter('min_track_hits', 3).value)
        self.track_max_age = int(self.declare_parameter('track_max_age', 15).value)
        frame_rate = int(self.declare_parameter('frame_rate', 15).value)
        self.expected_dt_ms = float(self.declare_parameter('expected_dt_ms', 100.0).value)

        tracker_args = SimpleNamespace(
            track_high_thresh=float(self.declare_parameter('track_high_thresh', 0.25).value),
            track_low_thresh=float(self.declare_parameter('track_low_thresh', 0.08).value),
            new_track_thresh=float(self.declare_parameter('new_track_thresh', 0.25).value),
            track_buffer=int(self.declare_parameter('track_buffer', 30).value),
            match_thresh=float(self.declare_parameter('match_thresh', 0.8).value),
            fuse_score=True,
            frame_rate=frame_rate,
        )
        try:
            self.tracker = BYTETracker(tracker_args, frame_rate=frame_rate)
        except TypeError:
            self.tracker = BYTETracker(tracker_args)

        self.class_to_id = {}
        self.id_to_class = {}
        self.frame_count = 0
        self.track_hits = {}
        self.track_last_seen = {}

        # Live tracker & frame-drop diagnostics
        self.last_frame_t = None
        self.drop_count = 0
        self.seen_ids = set()

        self.bridge = CvBridge()
        self.latest_frame = None
        self.trails = defaultdict(lambda: deque(maxlen=self.trail_len))

        self.pub = self.create_publisher(Detection2DArray, output_topic, 10)
        self.sub = self.create_subscription(Detection2DArray, input_topic, self.det_cb, 10)

        if self.publish_image:
            latest_only_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.img_sub = self.create_subscription(
                Image, image_topic, self.image_cb, latest_only_qos
            )
            self.img_pub = self.create_publisher(Image, '/vision/tracks_image', 10)

        self.get_logger().info(
            f'ByteTrack node active: {input_topic} -> {output_topic} '
            f'(min_hits={self.min_track_hits}, overlay={self.publish_image}, img={image_topic})'
        )

    def _get_cls_id(self, label: str) -> int:
        if label not in self.class_to_id:
            idx = len(self.class_to_id)
            self.class_to_id[label] = idx
            self.id_to_class[idx] = label
        return self.class_to_id[label]

    def _id_color(self, tid: int):
        # Deterministic distinct BGR color per track ID
        return (
            int((tid * 67 + 55) % 200 + 55),
            int((tid * 131 + 80) % 200 + 55),
            int((tid * 197 + 110) % 200 + 55),
        )

    def _draw_label(self, img, x1: int, y1: int, text: str, color, scale: float = 0.55, thickness: int = 2):
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        ty = y1 + th + 6 if y1 < th + 10 else y1 - 6
        bg_top = max(0, ty - th - 4)
        bg_bot = min(img.shape[0], ty + 4)
        bg_right = min(img.shape[1], x1 + tw + 6)
        cv2.rectangle(img, (x1, bg_top), (bg_right, bg_bot), (0, 0, 0), -1)
        cv2.putText(img, text, (x1 + 3, ty), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)

    def image_cb(self, msg: Image):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def _publish_overlay(self, out: Detection2DArray, dt_ms: float, is_drop: bool):
        if not self.publish_image or self.latest_frame is None:
            return

        vis = self.latest_frame.copy()
        h_img, w_img = vis.shape[:2]

        for det in out.detections:
            tid = int(det.id) if det.id.isdigit() else 0
            color = self._id_color(tid)

            cx = int(det.bbox.center.position.x)
            cy = int(det.bbox.center.position.y)
            bw = int(det.bbox.size_x)
            bh = int(det.bbox.size_y)
            x1 = max(0, cx - bw // 2)
            y1 = max(0, cy - bh // 2)
            x2 = min(w_img - 1, cx + bw // 2)
            y2 = min(h_img - 1, cy + bh // 2)

            cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)

            cls_id = det.results[0].hypothesis.class_id if det.results else 'obj'
            score = det.results[0].hypothesis.score if det.results else 0.0
            self._draw_label(vis, x1, y1, f'ID:{det.id} {cls_id} {score:.2f}', color)

            self.trails[tid].append((cx, cy))
            pts = list(self.trails[tid])
            for i in range(1, len(pts)):
                cv2.line(vis, pts[i - 1], pts[i], color, 2, lineType=cv2.LINE_AA)
            for px, py in pts:
                cv2.circle(vis, (px, py), 2, color, -1)

        self._draw_label(
            vis,
            10,
            25,
            f'ByteTrack | active tracks: {len(out.detections)}',
            (0, 255, 255),
            scale=0.6,
            thickness=2,
        )

        hud_color = (0, 0, 255) if is_drop else (0, 255, 0)
        self._draw_label(
            vis,
            10,
            52,
            f'dt:{dt_ms:4.0f}ms | drops:{self.drop_count} | total_IDs:{len(self.seen_ids)}',
            hud_color,
            scale=0.52,
            thickness=2,
        )

        out_msg = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
        out_msg.header = out.header
        self.img_pub.publish(out_msg)

    def det_cb(self, msg: Detection2DArray):
        self.frame_count += 1
        now_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now_sec == 0.0:
            now_sec = time.monotonic()
        dt_ms = (now_sec - self.last_frame_t) * 1000.0 if self.last_frame_t is not None else 0.0
        self.last_frame_t = now_sec
        is_drop = dt_ms > (self.expected_dt_ms * 1.8)
        if is_drop:
            self.drop_count += 1

        out = Detection2DArray()
        out.header = msg.header

        xywh_list, conf_list, cls_list = [], [], []
        for det in msg.detections:
            if not det.results:
                continue
            hyp = det.results[0].hypothesis
            xywh_list.append([
                det.bbox.center.position.x,
                det.bbox.center.position.y,
                det.bbox.size_x,
                det.bbox.size_y,
            ])
            conf_list.append(float(hyp.score))
            cls_list.append(float(self._get_cls_id(hyp.class_id)))

        dets_obj = _Detections(
            xywh=np.array(xywh_list, dtype=np.float32) if xywh_list else np.empty((0, 4), dtype=np.float32),
            conf=np.array(conf_list, dtype=np.float32) if conf_list else np.empty((0,), dtype=np.float32),
            cls=np.array(cls_list, dtype=np.float32) if cls_list else np.empty((0,), dtype=np.float32),
        )

        tracks = self.tracker.update(dets_obj)
        for t in tracks:
            x1, y1, x2, y2, track_id, score, cls_idx = t[:7]
            tid = int(track_id)
            self.track_hits[tid] = self.track_hits.get(tid, 0) + 1
            self.track_last_seen[tid] = self.frame_count
            if self.track_hits[tid] < self.min_track_hits:
                continue

            self.seen_ids.add(tid)

            det = Detection2D()
            det.header = msg.header
            det.id = str(tid)
            det.bbox.center.position.x = float((x1 + x2) / 2.0)
            det.bbox.center.position.y = float((y1 + y2) / 2.0)
            det.bbox.size_x = float(x2 - x1)
            det.bbox.size_y = float(y2 - y1)

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = self.id_to_class.get(int(cls_idx), 'unknown')
            hyp.hypothesis.score = float(score)
            det.results.append(hyp)
            out.detections.append(det)

        stale = [tid for tid, last in self.track_last_seen.items() if self.frame_count - last > self.track_max_age]
        for tid in stale:
            self.track_last_seen.pop(tid, None)
            self.track_hits.pop(tid, None)
            self.trails.pop(tid, None)

        self.pub.publish(out)
        self._publish_overlay(out, dt_ms, is_drop)


def main(args=None):
    rclpy.init(args=args)
    node = ByteTrackNode()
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