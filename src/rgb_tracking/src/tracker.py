"""Stream image-space YOLO tracks with no camera calibration, object catalogue or motion."""

from pathlib import Path

import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from .detector import DEFAULT_WEIGHTS, ObjectDetector
from .masks import distinct_masks
from .preview import desktop_window, draw_box

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def detections(image, boxes):
    result = Detection2DArray(header=image.header)
    for box in boxes:
        item = Detection2D(header=image.header, id=str(box.track_id))
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = box.label
        hypothesis.hypothesis.score = box.score
        item.results.append(hypothesis)
        item.bbox.center.position.x = box.cx * image.width
        item.bbox.center.position.y = box.cy * image.height
        item.bbox.size_x = box.width * image.width
        item.bbox.size_y = box.height * image.height
        result.detections.append(item)
    return result


class ImageTracker(Node):
    """Both ROS executables use the same detector, track IDs and output format."""

    def __init__(self, name, *, topic, display):
        super().__init__(name)
        self.topic = self.parameter("image_topic", topic)
        self.weights = self.parameter("weights", "") or DEFAULT_WEIGHTS
        self.confidence = self.parameter("confidence", .30)
        self.display = self.parameter("display", display)
        self.bridge = CvBridge()
        self.detector = self.window = None
        self.output = self.create_publisher(Detection2DArray, "~/detections", 1)
        self.create_subscription(Image, self.topic, self.image, SENSOR_QOS)

    def parameter(self, name, default):
        return self.declare_parameter(name, default).value

    def select(self, labels, title, segment=False, vocabulary=()):
        self.segment = segment
        weights = Path(self.weights).expanduser()
        masks = weights.with_name(weights.stem + "-seg.pt")
        if segment and masks.is_file():
            weights = masks
        if self.detector is None or self.detector.weights != weights:
            self.detector = ObjectDetector(weights, self.confidence)
        self.detector.select_target(labels, vocabulary)
        self.close_window()
        if self.display:
            self.window = desktop_window(f"RGB | {title}")

    def detect(self, message):
        frame = self.bridge.imgmsg_to_cv2(message, "bgr8")
        boxes = self.detector.detect(frame)
        if self.segment:
            boxes = distinct_masks(boxes)
        result = detections(message, boxes)
        self.output.publish(result)
        return frame, boxes, result

    def image(self, message):
        frame, boxes, _ = self.detect(message)
        if self.window is not None:
            for box in boxes:
                frame = draw_box(frame, box, label=f"{box.label} #{box.track_id}")
            self.window.show(frame)
            if not self.window.is_open():
                self.close_window()

    def close_window(self):
        if self.window is not None:
            self.window.close()
            self.window = None

    def destroy_node(self):
        self.close_window()
        return super().destroy_node()


def run(node_type=None):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        if node_type:
            node = node_type()
        else:
            node = ImageTracker("track_2d", topic="/camera/color/image_raw", display=False)
            target = node.parameter("target", "").strip()
            node.select([target] if target else [], target or "all classes")
            node.get_logger().info(f"Tracking {target or 'all classes'} on {node.topic}")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
