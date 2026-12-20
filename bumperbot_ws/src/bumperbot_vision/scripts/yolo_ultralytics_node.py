#!/usr/bin/env python3
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ultralytics import YOLO, YOLOWorld
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy


class YoloUltralyticsNode(Node):
    def __init__(self):
        super().__init__('yolo_ultralytics_node')

        image_topic = self.declare_parameter('image_topic', '/camera/image_raw').value
        image_qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        )
        model_path = self.declare_parameter('model_path', 'yolov8n.pt').value
        self.imgsz = int(self.declare_parameter('imgsz', 640).value)
        self.conf = float(self.declare_parameter('conf_threshold', 0.35).value)
        self.device = str(self.declare_parameter('device', '').value)  # '' = auto, 'cpu', '0'
        custom_classes = list(self.declare_parameter(
            'custom_classes',
            [
                'slipper', 'flip flop', 'shoe', 'sandal',
                'cable', 'sock', 'bottle', 'box', 'chair', 'couch', 'bed', 'person',
            ],
        ).value)

        self.bridge = CvBridge()
        if 'world' in model_path.lower():
            self.model = YOLOWorld(model_path)
            if custom_classes:
                self.model.set_classes(custom_classes)
            self.get_logger().info(
                f'Loaded YOLO-World model: {model_path} with {len(custom_classes)} classes (imgsz={self.imgsz})'
            )
        else:
            self.model = YOLO(model_path)
            self.get_logger().info(f'Loaded Ultralytics model: {model_path} (imgsz={self.imgsz})')

        self.det_pub = self.create_publisher(Detection2DArray, '/vision/detections_2d', 10)
        self.img_pub = self.create_publisher(Image, '/vision/detections_image', 10)

        self.sub = self.create_subscription(
                    Image, image_topic, self.image_cb, qos_profile_sensor_data
                )
        self.frame_count = 0

    def image_cb(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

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
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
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

            cv2.rectangle(annotated, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            cv2.putText(
                annotated,
                f'{label} {score:.2f}',
                (int(x1), max(15, int(y1) - 6)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2,
            )

        cv2.putText(
            annotated,
            f'Ultralytics: {infer_ms:.1f} ms | dets: {len(det_array.detections)}',
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )

        self.det_pub.publish(det_array)
        out_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
        out_msg.header = msg.header
        self.img_pub.publish(out_msg)

        self.frame_count += 1
        if self.frame_count % 20 == 0:
            self.get_logger().info(
                f'[Ultralytics] infer={infer_ms:.1f} ms | dets={len(det_array.detections)}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = YoloUltralyticsNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()