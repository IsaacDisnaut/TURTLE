import os

import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from cv_bridge import CvBridge

from object_detection_tracking.headless import resolve_gui, safe_imshow, close_windows

# COCO class names (YOLOv5 default).  These strings are emitted unchanged as
# Detection2D class_id values, which is what scan_detection_fusion's
# footprint table / zone routing are keyed on ('chair', 'couch', 'person', ...).
COCO_CLASSES = [
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat',
    'traffic light', 'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat',
    'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe', 'backpack',
    'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball',
    'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard', 'tennis racket',
    'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
    'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair',
    'couch', 'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse',
    'remote', 'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear', 'hair drier',
    'toothbrush'
]

# Model input is fixed at export time; one file per size, e.g. yolov5s_320.onnx
MODEL_DIR = os.path.expanduser('~/turtlebot3')


class ObjectDetector(Node):
    """YOLOv5 (ONNX / OpenCV DNN) detector.

    Publishes
      /detections        vision_msgs/Detection2DArray  -> scan_detection_fusion input
      /detections/text   std_msgs/String               human-readable summary
      /detections/image  sensor_msgs/Image             annotated frame (only when subscribed)

    Runs headless by default; set show_window:=true for an OpenCV window.
    """

    def __init__(self):
        super().__init__('object_detector')
        self.bridge = CvBridge()

        self.declare_parameter('input_size', 320)
        self.declare_parameter('model_path', '')
        self.declare_parameter('conf_threshold', 0.25)
        self.declare_parameter('nms_threshold', 0.45)
        self.declare_parameter('show_window', False)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('text_topic', '/detections/text')
        self.declare_parameter('annotated_topic', '/detections/image')

        self.input_size = self.get_parameter('input_size').value
        model_path = self.get_parameter('model_path').value or os.path.join(
            MODEL_DIR, f'yolov5s_{self.input_size}.onnx')
        self.conf_threshold = self.get_parameter('conf_threshold').value
        self.nms_threshold = self.get_parameter('nms_threshold').value
        self.show_window = resolve_gui(self, self.get_parameter('show_window').value)

        # Load YOLO ONNX model with OpenCV DNN (no torch needed)
        if not os.path.isfile(model_path):
            raise FileNotFoundError(f'YOLO ONNX model not found: {model_path}')
        self.net = cv2.dnn.readNetFromONNX(model_path)
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
        cv2.setNumThreads(os.cpu_count() or 4)
        self.get_logger().info(
            f'Loaded YOLO model: {model_path} (gui={"on" if self.show_window else "off"})')

        # Subscribe to camera topic; depth 1 so we always process the newest frame
        # instead of falling behind on a backlog
        self.subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.image_callback, 1)

        self.det_pub = self.create_publisher(
            Detection2DArray, self.get_parameter('detections_topic').value, 10)
        self.text_pub = self.create_publisher(
            String, self.get_parameter('text_topic').value, 10)
        self.image_pub = self.create_publisher(
            Image, self.get_parameter('annotated_topic').value, 1)

    def detect(self, frame):
        """Run YOLOv5 inference, return list of (class_id, confidence, [x, y, w, h])."""
        h, w = frame.shape[:2]

        # Letterbox to a square input so aspect ratio is preserved
        size = max(h, w)
        padded = np.zeros((size, size, 3), dtype=np.uint8)
        padded[:h, :w] = frame
        scale = size / self.input_size

        blob = cv2.dnn.blobFromImage(
            padded, 1 / 255.0, (self.input_size, self.input_size), swapRB=True, crop=False)
        self.net.setInput(blob)
        # Output shape: (1, N, 85) -> [cx, cy, w, h, obj_conf, 80 class scores]
        preds = self.net.forward('output')[0]

        scores = preds[:, 5:] * preds[:, 4:5]
        class_ids = np.argmax(scores, axis=1)
        confidences = scores[np.arange(len(scores)), class_ids]
        keep = confidences > self.conf_threshold

        boxes = []
        for cx, cy, bw, bh in preds[keep, :4]:
            # Clip to the real image (the letterbox padding is outside it)
            x0 = max(0, int((cx - bw / 2) * scale))
            y0 = max(0, int((cy - bh / 2) * scale))
            x1 = min(w, int((cx + bw / 2) * scale))
            y1 = min(h, int((cy + bh / 2) * scale))
            boxes.append([x0, y0, max(0, x1 - x0), max(0, y1 - y0)])
        class_ids = class_ids[keep]
        confidences = confidences[keep].astype(float).tolist()

        indices = cv2.dnn.NMSBoxes(boxes, confidences, self.conf_threshold, self.nms_threshold)
        return [(int(class_ids[i]), confidences[i], boxes[i]) for i in np.array(indices).flatten()]

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Run YOLO inference
        detections = self.detect(frame)

        det_array = Detection2DArray()
        det_array.header = msg.header  # keep camera stamp + frame_id for fusion
        summary = []
        for class_id, confidence, (x, y, bw, bh) in detections:
            label = COCO_CLASSES[class_id] if class_id < len(COCO_CLASSES) else str(class_id)
            summary.append(f'{label} ({confidence:.2f})')

            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = x + bw / 2.0
            det.bbox.center.position.y = y + bh / 2.0
            det.bbox.size_x = float(bw)
            det.bbox.size_y = float(bh)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = float(confidence)
            det.results.append(hyp)
            det_array.detections.append(det)

            cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 0), 2)
            cv2.putText(frame, f'{label} {confidence:.2f}', (x, max(y - 5, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        # Always publish (an empty array tells consumers "nothing seen now")
        self.det_pub.publish(det_array)
        if summary:
            self.text_pub.publish(String(data=', '.join(summary)))

        # Annotated frame for rqt_image_view / RViz / web viewers (headless-friendly)
        if self.image_pub.get_subscription_count() > 0:
            out = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            out.header = msg.header
            self.image_pub.publish(out)

        if self.show_window:
            self.show_window = safe_imshow(self, 'YOLO Detection', frame)
            if not self.show_window:
                close_windows()


def main():
    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        close_windows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
