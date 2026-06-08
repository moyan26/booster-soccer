#!/usr/bin/env python3
"""
Vision Fusion Node for Booster K1

Combines outputs from ball_detector, field_detector, and robot_detector
to produce a unified world-state estimate. Handles temporal filtering
and coordinate transforms.

Subscribes to:
  - /vision/balls (BallDetectionArray)
  - /vision/field (FieldDetection)
  - /vision/robots (RobotDetection)
  - /imu/data (sensor_msgs/Imu)

Publishes:
  - /vision/world_state (custom)  # TODO: define WorldState message
"""

import rclpy
from rclpy.node import Node
from collections import deque
import numpy as np

from booster_msgs.msg import (
    BallDetectionArray,
    FieldDetection,
    RobotDetection,
)
from sensor_msgs.msg import Imu


class VisionFusion(Node):
    """Fuses multiple vision inputs with temporal filtering."""

    def __init__(self):
        super().__init__('vision_fusion')

        # Parameters
        self.declare_parameter('ball_history_size', 10)
        self.declare_parameter('robot_history_size', 5)
        self.declare_parameter('max_ball_age_sec', 2.0)
        self.declare_parameter('imu_frame', 'imu_link')

        self.ball_hist_size = self.get_parameter('ball_history_size').value
        self.robot_hist_size = self.get_parameter('robot_history_size').value
        self.max_ball_age = self.get_parameter('max_ball_age_sec').value

        # Subscribers
        self.ball_sub = self.create_subscription(
            BallDetectionArray, '/vision/balls', self.ball_callback, 10)
        self.field_sub = self.create_subscription(
            FieldDetection, '/vision/field', self.field_callback, 10)
        self.robot_sub = self.create_subscription(
            RobotDetection, '/vision/robots', self.robot_callback, 10)
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10)

        # State storage with temporal filtering
        self.ball_history = deque(maxlen=self.ball_hist_size)
        self.robot_history = deque(maxlen=self.robot_hist_size)
        self.latest_field = None
        self.latest_imu = None

        # Filtered state
        self.filtered_ball_pos = None  # (x, y, z) in camera frame
        self.filtered_ball_vel = None  # (vx, vy, vz)

        self.get_logger().info('VisionFusion initialized.')

    def ball_callback(self, msg: BallDetectionArray):
        """Process ball detections with temporal smoothing."""
        now = self.get_clock().now()
        self.ball_history.append((now, msg))

        # Remove old detections
        cutoff = now - rclpy.duration.Duration(
            seconds=self.max_ball_age)
        while (self.ball_history and
               self.ball_history[0][0] < cutoff):
            self.ball_history.popleft()

        # Apply median/mean filter for position stability
        if self.ball_history:
            positions = []
            for _, det_array in self.ball_history:
                for det in det_array.detections:
                    if det.z > 0:
                        positions.append([det.x, det.y, det.z])

            if positions:
                self.filtered_ball_pos = np.median(positions, axis=0)
                self.get_logger().debug(
                    f'Filtered ball: {self.filtered_ball_pos}',
                    throttle_duration_sec=1.0)

    def field_callback(self, msg: FieldDetection):
        """Store latest field detection."""
        self.latest_field = msg

    def robot_callback(self, msg: RobotDetection):
        """Track robot detections."""
        now = self.get_clock().now()
        self.robot_history.append((now, msg))

    def imu_callback(self, msg: Imu):
        """Store latest IMU data for orientation compensation."""
        self.latest_imu = msg

    def get_ball_position(self):
        """Get filtered ball position. Returns (x, y, z) or None."""
        return self.filtered_ball_pos

    def get_field_info(self):
        """Get latest field detection."""
        return self.latest_field

    def get_robot_positions(self):
        """Get recent robot positions."""
        return [
            (t, d) for t, d in self.robot_history
            if (self.get_clock().now() - t).nanoseconds / 1e9 < 1.0
        ]


def main(args=None):
    rclpy.init(args=args)
    node = VisionFusion()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
