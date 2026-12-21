#!/usr/bin/env python3
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.node import Node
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
        self.min_track_hits = int(self.declare_parameter('min_track_hits', 3).value)
        self.track_max_age = int(self.declare_parameter('track_max_age', 15).value)
        frame_rate = int(self.declare_parameter('frame_rate', 15).value)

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

        self.pub = self.create_publisher(Detection2DArray, output_topic, 10)
        self.sub = self.create_subscription(Detection2DArray, input_topic, self.det_cb, 10)
        self.get_logger().info(
            f'ByteTrack node active: {input_topic} -> {output_topic} (min_hits={self.min_track_hits})'
        )

    def _get_cls_id(self, label: str) -> int:
        if label not in self.class_to_id:
            idx = len(self.class_to_id)
            self.class_to_id[label] = idx
            self.id_to_class[idx] = label
        return self.class_to_id[label]

    def det_cb(self, msg: Detection2DArray):
        self.frame_count += 1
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

        self.pub.publish(out)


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