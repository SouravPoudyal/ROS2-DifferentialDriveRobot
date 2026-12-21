#!/usr/bin/env python3
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from ultralytics import YOLO, YOLOWorld
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class YoloUltralyticsNode(Node):
    def __init__(self):
        super().__init__('yolo_ultralytics_node')

        image_topic = self.declare_parameter('image_topic', '/camera/image_raw').value
        output_topic = self.declare_parameter('output_topic', '/vision/detections_2d').value
        model_path = self.declare_parameter('model_path', 'yolov8n.pt').value
        self.imgsz = int(self.declare_parameter('imgsz', 640).value)
        self.conf = float(self.declare_parameter('conf_threshold', 0.35).value)
        self.device = str(self.declare_parameter('device', '').value)  # '' = auto, 'cpu', '0'
        self.max_fps = float(self.declare_parameter('max_fps', 15.0).value)  # 0.0 = uncapped
        custom_classes = list(self.declare_parameter(
            'custom_classes',
            [
                'slipper', 'flip flop', 'shoe', 'sandal',
                'cable', 'sock', 'bottle', 'box', 'chair', 'couch', 'bed', 'person',
            ],
        ).value)

        self.bridge = CvBridge()
        if 'world' in model_path.lower() and 'bumperbot' not in model_path.lower():
            self.model = YOLOWorld(model_path)
            if custom_classes:
                self.model.set_classes(custom_classes)
            self.get_logger().info(
                f'Loaded YOLO-World model: {model_path} with {len(custom_classes)} classes '
                f'(imgsz={self.imgsz}, max_fps={self.max_fps}, out={output_topic})'
            )
        else:
            self.model = YOLO(model_path)
            self.get_logger().info(
                f'Loaded Ultralytics model: {model_path} '
                f'(imgsz={self.imgsz}, max_fps={self.max_fps}, out={output_topic})'
            )

        latest_only_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.det_pub = self.create_publisher(Detection2DArray, output_topic, 10)
        self.img_pub = self.create_publisher(Image, '/vision/detections_image', 10)

        self.sub = self.create_subscription(
            Image, image_topic, self.image_cb, latest_only_qos
        )
        self.frame_count = 0
        self.last_infer_time = 0.0

    def _draw_label(self, img, x1: int, y1: int, text: str, color, scale: float = 0.55, thickness: int = 2):
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        ty = y1 + th + 6 if y1 < th + 10 else y1 - 6
        bg_top = max(0, ty - th - 4)
        bg_bot = min(img.shape[0], ty + 4)
        bg_right = min(img.shape[1], x1 + tw + 6)
        cv2.rectangle(img, (x1, bg_top), (bg_right, bg_bot), (0, 0, 0), -1)
        cv2.putText(img, text, (x1 + 3, ty), cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness)

    def image_cb(self, msg: Image):
        now = time.perf_counter()
        if self.max_fps > 0.0 and (now - self.last_infer_time) < (1.0 / self.max_fps):
            return
        self.last_infer_time = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.frame_count += 1

        t0 = time.perf_counter()
        results = self.model.predict(
            frame,
            imgsz=self.imgsz,
            conf=self.conf,
            device=self.device if self.device else None,
            verbose=False,
        )[0]
        infer_ms = (time.perf_counter() - t0) * 1000.0

        det_array = Detection2DArray()
        det_array.header = msg.header
        annotated = frame.copy()

        if results.boxes is not None:
            for box in results.boxes:
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                ix1, iy1, ix2, iy2 = int(x1), int(y1), int(x2), int(y2)
                cls_id = int(box.cls[0].item())
                score = float(box.conf[0].item())
                label = results.names[cls_id]

                det = Detection2D()
                det.header = msg.header
                det.bbox.center.position.x = (x1 + x2) / 2.0
                det.bbox.center.position.y = (y1 + y2) / 2.0
                det.bbox.size_x = x2 - x1
                det.bbox.size_y = y2 - y1

                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = label
                hyp.hypothesis.score = score
                det.results.append(hyp)
                det_array.detections.append(det)

                cv2.rectangle(annotated, (ix1, iy1), (ix2, iy2), (0, 255, 0), 2)
                self._draw_label(annotated, ix1, iy1, f'{label} {score:.2f}', (0, 255, 0))

        self._draw_label(
            annotated,
            10,
            25,
            f'YOLO: {infer_ms:.1f} ms | dets: {len(det_array.detections)}',
            (0, 255, 255),
            scale=0.6,
            thickness=2,
        )

        self.det_pub.publish(det_array)
        out_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        out_msg.header = msg.header
        self.img_pub.publish(out_msg)

        if self.frame_count % 20 == 0:
            self.get_logger().info(
                f'[YOLO] infer={infer_ms:.1f} ms | dets={len(det_array.detections)}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = YoloUltralyticsNode()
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