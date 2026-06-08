#!/usr/bin/env python3
"""
Field Detector Node for Booster K1

Detects field lines and goal posts using classical computer vision
and optionally YOLO for goal detection.

Subscribes to:
  - /camera/color/image_raw (sensor_msgs/Image)

Publishes:
  - /vision/field (booster_msgs/FieldDetection)
  - /vision/field/debug (sensor_msgs/Image)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from booster_msgs.msg import FieldDetection, GoalDetection, FieldLineDetection


class FieldDetector(Node):
    """Detects field lines and goals using classical CV and optional ML."""

    def __init__(self):
        super().__init__('field_detector')

        # Parameters
        self.declare_parameter('goal_model_path', 'goal_v8n.engine')
        self.declare_parameter('use_ml_goal', True)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('field_green_lower', [40, 40, 40])
        self.declare_parameter('field_green_upper', [80, 255, 255])
        self.declare_parameter('white_threshold', 180)
        self.declare_parameter('line_min_length', 50)

        self.use_ml_goal = self.get_parameter('use_ml_goal').value
        self.pub_debug = self.get_parameter('publish_debug').value
        self.green_lower = np.array(
            self.get_parameter('field_green_lower').value)
        self.green_upper = np.array(
            self.get_parameter('field_green_upper').value)
        self.white_thresh = self.get_parameter('white_threshold').value
        self.line_min_length = self.get_parameter('line_min_length').value

        sensor_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.rgb_sub = self.create_subscription(
            Image, '/camera/color/image_raw',
            self.rgb_callback, sensor_qos)

        self.field_pub = self.create_publisher(
            FieldDetection, '/vision/field', 10)

        if self.pub_debug:
            self.debug_pub = self.create_publisher(
                Image, '/vision/field/debug', 10)

        self.bridge = CvBridge()
        self.goal_model = None

        if self.use_ml_goal:
            self._load_goal_model()

        self.get_logger().info('FieldDetector initialized.')

    def _load_goal_model(self):
        """Load YOLO model for goal detection."""
        try:
            from ultralytics import YOLO
            model_path = self.get_parameter('goal_model_path').value
            self.goal_model = YOLO(model_path, task='detect')
            self.get_logger().info(f'Loaded goal model: {model_path}')
        except Exception as e:
            self.get_logger().warn(f'Goal model not loaded: {e}')

    def rgb_callback(self, msg: Image):
        """Detect field lines and goals."""
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion: {e}')
            return

        h, w = frame.shape[:2]
        field_detection = FieldDetection()
        field_detection.header = msg.header

        debug_frame = frame.copy() if self.pub_debug else None

        # Detect field lines using classical CV
        lines = self._detect_field_lines(frame, h, w)
        for line_data in lines:
            line_msg = FieldLineDetection()
            line_msg.header = msg.header
            line_msg.type = line_data['type']
            line_msg.confidence = line_data['confidence']
            # Normalize points
            line_msg.points_x = [p[0] / w for p in line_data['points']]
            line_msg.points_y = [p[1] / h for p in line_data['points']]
            field_detection.lines.append(line_msg)

            if debug_frame is not None:
                pts = np.array(line_data['points'], dtype=np.int32)
                cv2.polylines(debug_frame, [pts], False,
                              (0, 255, 0), 2)

        # Detect goals using ML or classical
        goals = self._detect_goals(frame, h, w)
        for goal_data in goals:
            goal_msg = GoalDetection()
            goal_msg.header = msg.header
            goal_msg.type = goal_data['type']
            goal_msg.center_x = goal_data['center_x'] / w
            goal_msg.center_y = goal_data['center_y'] / h
            goal_msg.width = goal_data['width'] / w
            goal_msg.height = goal_data['height'] / h
            goal_msg.confidence = goal_data['confidence']
            goal_msg.x = goal_data.get('x', 0.0)
            goal_msg.y = goal_data.get('y', 0.0)
            goal_msg.z = goal_data.get('z', 0.0)
            field_detection.goals.append(goal_msg)

            if debug_frame is not None:
                x, y, bw, bh = goal_data['bbox']
                cv2.rectangle(debug_frame, (x, y), (x + bw, y + bh),
                              (0, 0, 255), 2)

        self.field_pub.publish(field_detection)

        if self.pub_debug:
            debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)

    def _detect_field_lines(self, frame, h, w):
        """Detect white field lines using classical CV."""
        lines = []

        # Convert to HSV and mask green field
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        green_mask = cv2.inRange(hsv, self.green_lower, self.green_upper)

        # Extract white regions (field lines) on the green field
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # Only consider green field areas
        white_mask = (gray > self.white_thresh).astype(np.uint8) * 255
        white_mask = cv2.bitwise_and(white_mask, white_mask,
                                     mask=green_mask)

        # Find contours
        contours, _ = cv2.findContours(
            white_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for contour in contours:
            # Filter small contours
            if cv2.arcLength(contour, False) < self.line_min_length:
                continue

            # Simplify contour to line segments
            epsilon = 0.01 * cv2.arcLength(contour, True)
            approx = cv2.approxPolyDP(contour, epsilon, True)

            if len(approx) >= 2:
                points = [(p[0][0], p[0][1]) for p in approx]
                lines.append({
                    'type': FieldLineDetection.FIELD_LINE,
                    'points': points,
                    'confidence': 0.8,
                })

        return lines

    def _detect_goals(self, frame, h, w):
        """Detect goal posts using ML model or classical heuristics."""
        goals = []

        if self.use_ml_goal and self.goal_model is not None:
            try:
                results = self.goal_model(frame, verbose=False,
                                          conf=0.4, iou=0.5)
                for result in results:
                    if result.boxes is None:
                        continue
                    for box in result.boxes:
                        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                        cls = int(box.cls[0])
                        conf = float(box.conf[0])

                        goal_type = GoalDetection.LEFT_POST
                        if cls == 1:
                            goal_type = GoalDetection.RIGHT_POST
                        elif cls == 2:
                            goal_type = GoalDetection.CROSSBAR

                        goals.append({
                            'type': goal_type,
                            'bbox': (int(x1), int(y1),
                                     int(x2 - x1), int(y2 - y1)),
                            'center_x': (x1 + x2) / 2.0,
                            'center_y': (y1 + y2) / 2.0,
                            'width': x2 - x1,
                            'height': y2 - y1,
                            'confidence': conf,
                            'x': 0.0, 'y': 0.0, 'z': 0.0,
                        })
            except Exception as e:
                self.get_logger().warn(f'ML goal detection: {e}')

        return goals


def main(args=None):
    rclpy.init(args=args)
    node = FieldDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
