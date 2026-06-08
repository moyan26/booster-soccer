#!/usr/bin/env python3
"""
Robot Detector Node for Booster K1

Detects other robots (teammates and opponents) on the field.
Uses YOLO detection for robot bodies and jersey color classification.

Subscribes to:
  - /camera/color/image_raw (sensor_msgs/Image)

Publishes:
  - /vision/robots (booster_msgs/RobotDetectionArray message)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import numpy as np
import cv2
from cv_bridge import CvBridge

from sensor_msgs.msg import Image
from booster_msgs.msg import RobotDetection
from std_msgs.msg import Header


class RobotDetector(Node):
    """Detects other robots and classifies them as teammate or opponent."""

    def __init__(self):
        super().__init__('robot_detector')

        self.declare_parameter('model_path', 'robot_v8n.engine')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('use_tensorrt', True)
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('teammate_color', 'blue')  # blue or red

        self.conf_thresh = self.get_parameter('confidence_threshold').value
        self.use_trt = self.get_parameter('use_tensorrt').value
        self.pub_debug = self.get_parameter('publish_debug').value
        self.teammate_color = self.get_parameter('teammate_color').value

        sensor_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

        self.rgb_sub = self.create_subscription(
            Image, '/camera/color/image_raw',
            self.rgb_callback, sensor_qos)

        self.robot_pub = self.create_publisher(
            RobotDetection, '/vision/robots', 10)

        if self.pub_debug:
            self.debug_pub = self.create_publisher(
                Image, '/vision/robots/debug', 10)

        self.bridge = CvBridge()
        self.model = None
        self._load_model()

        self.get_logger().info('RobotDetector initialized.')

    def _load_model(self):
        try:
            from ultralytics import YOLO
            model_path = self.get_parameter('model_path').value
            self.model = YOLO(model_path, task='detect')
            self.get_logger().info(f'Robot model loaded: {model_path}')
        except Exception as e:
            self.get_logger().warn(f'Model not loaded: {e}')

    def rgb_callback(self, msg: Image):
        if self.model is None:
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Image conversion: {e}')
            return

        h, w = frame.shape[:2]

        results = self.model(frame, verbose=False,
                             conf=self.conf_thresh, iou=0.5)

        for result in results:
            if result.boxes is None:
                continue

            for box in result.boxes:
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                conf = float(box.conf[0])

                if conf < self.conf_thresh:
                    continue

                detection = RobotDetection()
                detection.header = msg.header
                detection.center_x = ((x1 + x2) / 2.0) / w
                detection.center_y = ((y1 + y2) / 2.0) / h
                detection.width = (x2 - x1) / w
                detection.height = (y2 - y1) / h
                detection.confidence = conf

                # Classify as teammate or opponent by jersey color
                detection.robot_type = self._classify_robot_type(
                    frame, int(x1), int(y1), int(x2), int(y2))

                self.robot_pub.publish(detection)

                if self.pub_debug:
                    color = (0, 255, 0) if detection.robot_type == \
                        RobotDetection.TEAMMATE else (0, 0, 255)
                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), color, 2)
                    label = 'Teammate' if detection.robot_type == \
                        RobotDetection.TEAMMATE else 'Opponent'
                    cv2.putText(frame, label, (int(x1), int(y1) - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

        if self.pub_debug:
            debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)

    def _classify_robot_type(self, frame, x1, y1, x2, y2):
        """Classify robot as teammate or opponent based on jersey color."""
        # Extract torso region (upper portion of detection)
        torso_y1 = y1
        torso_y2 = y1 + int((y2 - y1) * 0.6)
        torso_x1 = max(0, x1)
        torso_x2 = min(frame.shape[1], x2)
        torso_y1 = max(0, torso_y1)
        torso_y2 = min(frame.shape[0], torso_y2)

        if torso_y2 <= torso_y1 or torso_x2 <= torso_x1:
            return RobotDetection.UNKNOWN

        torso_roi = frame[torso_y1:torso_y2, torso_x1:torso_x2]

        # Convert to HSV and get dominant color
        hsv = cv2.cvtColor(torso_roi, cv2.COLOR_BGR2HSV)

        # Blue range
        blue_low = np.array([100, 50, 50])
        blue_high = np.array([130, 255, 255])
        blue_mask = cv2.inRange(hsv, blue_low, blue_high)
        blue_pixels = cv2.countNonZero(blue_mask)

        # Red range (wraps around 0)
        red_low1 = np.array([0, 50, 50])
        red_high1 = np.array([10, 255, 255])
        red_low2 = np.array([170, 50, 50])
        red_high2 = np.array([180, 255, 255])
        red_mask1 = cv2.inRange(hsv, red_low1, red_high1)
        red_mask2 = cv2.inRange(hsv, red_low2, red_high2)
        red_pixels = cv2.countNonZero(red_mask1) + cv2.countNonZero(red_mask2)

        if self.teammate_color == 'blue':
            if blue_pixels > red_pixels * 1.5:
                return RobotDetection.TEAMMATE
            elif red_pixels > blue_pixels * 1.5:
                return RobotDetection.OPPONENT
        else:  # teammate is red
            if red_pixels > blue_pixels * 1.5:
                return RobotDetection.TEAMMATE
            elif blue_pixels > red_pixels * 1.5:
                return RobotDetection.OPPONENT

        return RobotDetection.UNKNOWN


def main(args=None):
    rclpy.init(args=args)
    node = RobotDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
