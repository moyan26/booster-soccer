#!/usr/bin/env python3
"""
Ball Detector Node for Booster K1

Detects the soccer ball using YOLO-v8 with TensorRT acceleration.
Publishes BallDetectionArray messages with 2D and 3D ball information.

Subscribes to:
  - /camera/color/image_raw (sensor_msgs/Image)
  - /camera/depth/image_raw (sensor_msgs/Image) [optional]

Publishes:
  - /vision/balls (booster_msgs/BallDetectionArray)
  - /vision/balls/debug (sensor_msgs/Image) [debug overlay]
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image, CameraInfo
from booster_msgs.msg import BallDetection, BallDetectionArray


class BallDetector(Node):
    """YOLO-based ball detection node optimized for Jetson Orin NX."""

    def __init__(self):
        super().__init__('ball_detector')

        # Declare parameters
        self.declare_parameter('model_path', 'ball_v8n.engine')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('nms_threshold', 0.45)
        self.declare_parameter('ball_class_id', 0)
        self.declare_parameter('use_tensorrt', True)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('depth_enabled', True)

        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.nms_thresh = self.get_parameter('nms_threshold').value
        self.ball_class = self.get_parameter('ball_class_id').value
        self.use_trt = self.get_parameter('use_tensorrt').value
        self.pub_debug = self.get_parameter('publish_debug').value
        self.depth_enabled = self.get_parameter('depth_enabled').value

        # QoS profile for sensor data
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        # Subscribers
        self.rgb_sub = self.create_subscription(
            Image, '/camera/color/image_raw',
            self.rgb_callback, sensor_qos)

        if self.depth_enabled:
            self.depth_sub = self.create_subscription(
                Image, '/camera/depth/image_raw',
                self.depth_callback, sensor_qos)

        # Publishers
        self.ball_pub = self.create_publisher(
            BallDetectionArray, '/vision/balls', 10)

        if self.pub_debug:
            self.debug_pub = self.create_publisher(
                Image, '/vision/balls/debug', 10)

        # CV bridge
        self.bridge = CvBridge()

        # Model (lazy loaded)
        self.model = None
        self.latest_depth = None
        self.camera_matrix = None
        self.fx, self.fy, self.cx, self.cy = None, None, None, None

        self.get_logger().info('BallDetector initialized. '
                               f'TRT: {self.use_trt}, '
                               f'Conf: {self.conf_thresh}')

        # Load model
        self._load_model()

    def _load_model(self):
        """Load YOLO model with optional TensorRT acceleration."""
        try:
            from ultralytics import YOLO
            model_path = self.get_parameter('model_path').value

            if self.use_trt and model_path.endswith('.engine'):
                self.model = YOLO(model_path, task='detect')
                self.get_logger().info(f'Loaded TensorRT model: {model_path}')
            else:
                self.model = YOLO(model_path, task='detect')
                self.get_logger().info(f'Loaded model: {model_path}')

        except ImportError:
            self.get_logger().error(
                'ultralytics not installed. '
                'Install with: pip install ultralytics')
        except FileNotFoundError:
            self.get_logger().warn(
                f'Model file not found: {model_path}. '
                'Will retry on first inference.')

    def depth_callback(self, msg: Image):
        """Store latest depth image."""
        try:
            self.latest_depth = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='16UC1')
        except Exception as e:
            self.get_logger().warn(f'Depth conversion failed: {e}')

    def rgb_callback(self, msg: Image):
        """Process RGB image and detect balls."""
        if self.model is None:
            self._load_model()
            if self.model is None:
                return

        try:
            # Convert ROS image to OpenCV
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion failed: {e}')
            return

        h, w = frame.shape[:2]

        # Run YOLO inference
        results = self.model(frame, verbose=False, conf=self.conf_thresh,
                             iou=self.nms_thresh, classes=[self.ball_class])

        # Build detection array
        detection_array = BallDetectionArray()
        detection_array.header = msg.header

        for result in results:
            boxes = result.boxes
            if boxes is None:
                continue

            for box in boxes:
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                conf = float(box.conf[0])

                if conf < self.conf_thresh:
                    continue

                detection = BallDetection()
                detection.header = msg.header

                # Normalized 2D coordinates
                detection.center_x = ((x1 + x2) / 2.0) / w
                detection.center_y = ((y1 + y2) / 2.0) / h
                detection.width = (x2 - x1) / w
                detection.height = (y2 - y1) / h
                detection.confidence = conf

                # 3D position from depth
                detection = self._estimate_3d(detection, x1, y1, x2, y2, h, w)

                # Ball state (simple heuristic based on size change)
                detection.state = self._classify_ball_state(detection)

                detection_array.detections.append(detection)

                # Draw debug overlay
                if self.pub_debug:
                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), (0, 255, 255), 2)
                    cv2.putText(frame, f'Ball {conf:.2f}',
                                (int(x1), int(y1) - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (0, 255, 255), 2)

        self.ball_pub.publish(detection_array)

        if self.pub_debug:
            debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)

    def _estimate_3d(self, detection: BallDetection,
                     x1: float, y1: float, x2: float, y2: float,
                     h: int, w: int) -> BallDetection:
        """Estimate 3D ball position using depth image."""
        if self.latest_depth is None or not self.depth_enabled:
            detection.x = 0.0
            detection.y = 0.0
            detection.z = 0.0
            return detection

        try:
            # Get center point depth
            cx = int((x1 + x2) / 2)
            cy = int((y1 + y2) / 2)

            # Clip to image bounds
            cx = max(0, min(cx, self.latest_depth.shape[1] - 1))
            cy = max(0, min(cy, self.latest_depth.shape[0] - 1))

            depth_mm = self.latest_depth[cy, cx]
            depth_m = depth_mm / 1000.0  # Convert mm to meters

            if depth_m <= 0 or depth_m > 10.0:
                detection.x = 0.0
                detection.y = 0.0
                detection.z = 0.0
                return detection

            # Simple pinhole projection (fx, fy estimated from FOV)
            # These should be calibrated per camera - using defaults
            fx = fy = w / 2.0  # Rough estimate: FOV ~90 deg
            px, py = w / 2.0, h / 2.0

            detection.z = depth_m
            detection.x = (cx - px) * depth_m / fx
            detection.y = (cy - py) * depth_m / fy

        except Exception as e:
            self.get_logger().warn(f'Depth estimation failed: {e}')
            detection.x = 0.0
            detection.y = 0.0
            detection.z = 0.0

        return detection

    def _classify_ball_state(self, detection: BallDetection) -> int:
        """Classify ball state based on detection characteristics."""
        # Simple heuristic: check if ball is in the lower portion (near feet)
        if detection.center_y > 0.6:
            return BallDetection.BALL_STATIC
        elif detection.center_y > 0.4:
            return BallDetection.BALL_ROLLING
        else:
            return BallDetection.BALL_MOVING


def main(args=None):
    rclpy.init(args=args)
    node = BallDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
