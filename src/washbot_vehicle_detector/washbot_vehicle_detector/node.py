"""Latest-frame cache + std_srvs/Trigger; inference only inside a request."""
import json
import math
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .detector import VehicleDetector


class VehicleDetectorNode(Node):
    def __init__(self):
        super().__init__("vehicle_detector")
        self.declare_parameter("image_topic", "/washbot/camera/color/image_raw")
        self.declare_parameter("confidence_threshold", 0.40)
        self.declare_parameter("nms_threshold", 0.45)
        self.declare_parameter("input_size", 640)
        self.declare_parameter("model_path", "")
        self.declare_parameter("max_image_age_seconds", 5.0)
        parameter = lambda name: self.get_parameter(name).value
        self.max_age = float(parameter("max_image_age_seconds"))
        if not math.isfinite(self.max_age) or not self.max_age > 0:
            raise ValueError("max_image_age_seconds must be positive")
        # Initialization failure prevents service creation and exits with error.
        try:
            self.detector = VehicleDetector(
                confidence_threshold=parameter("confidence_threshold"),
                nms_threshold=parameter("nms_threshold"), input_size=parameter("input_size"),
                model_path=parameter("model_path") or None)
        except Exception as error:
            self.get_logger().fatal("BPU model initialization failed: %s" % error)
            self.destroy_node()
            raise
        self.bridge = CvBridge()
        self.latest = None
        self.received_at = 0.0
        self.subscription = self.create_subscription(
            Image, parameter("image_topic"), self.cache_image,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.detected_publisher = self.create_publisher(Bool, "/vehicle/detected", 10)
        self.result_publisher = self.create_publisher(String, "/vehicle/result", 10)
        self.service = self.create_service(Trigger, "/vehicle/detect", self.detect_once)
        self.get_logger().info(
            "Loaded one vehicle model on %s; caching %s; waiting for /vehicle/detect" %
            (self.detector.runtime, parameter("image_topic")))

    def cache_image(self, message):
        self.latest = message
        self.received_at = time.monotonic()

    def detect_once(self, request, response):
        del request
        if self.latest is None:
            response.success = False
            response.message = json.dumps({"error": "no_image", "detail": "No camera image has been received"})
            return response
        if time.monotonic() - self.received_at > self.max_age:
            response.success = False
            response.message = json.dumps({"error": "stale_image", "detail": "Latest image is older than max_image_age_seconds"})
            return response
        message = self.latest
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
            result = self.detector.detect(image)
            self.detected_publisher.publish(Bool(data=result["present"]))
            self.result_publisher.publish(String(data=json.dumps({
                **result, "image_header": {"frame_id": message.header.frame_id,
                "stamp": {"sec": message.header.stamp.sec, "nanosec": message.header.stamp.nanosec}},
                "timings_ms": self.detector.last_timings_ms})))
            response.success = True
            response.message = json.dumps(result)
        except Exception as error:
            self.get_logger().error("Vehicle detection failed: %s" % error)
            response.success = False
            response.message = json.dumps({"error": "inference_failed", "detail": str(error)})
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleDetectorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
