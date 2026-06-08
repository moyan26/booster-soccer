#!/usr/bin/env python3
"""
Brain Node - Main Decision-Making Node for Booster K1

This is the central intelligence unit that:
1. Receives vision detections (ball, field, robots)
2. Receives game state from GameController
3. Runs the behavior tree for the assigned role
4. Outputs motion commands to the K1 motion controller

Subscribes to:
  - /vision/balls (BallDetectionArray)
  - /vision/field (FieldDetection)
  - /vision/robots (RobotDetection)
  - /game/state (GameState)
  - /team/command (TeamCommand)
  - /team/teammates (RobotState array)

Publishes:
  - /brain/command (WalkCommand / KickCommand)
  - /brain/robot_state (RobotState)
  - /brain/debug/behavior_status (String)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

import numpy as np
from enum import Enum

from booster_msgs.msg import (
    BallDetectionArray, FieldDetection, RobotDetection,
    GameState, TeamCommand, RobotState,
)
from std_msgs.msg import String, Float32MultiArray

from .behavior_tree import (
    BehaviorTree,
    ROLE_TREE_BUILDERS,
    NodeStatus,
    ball_visible, ball_near, ball_in_kick_range,
    facing_goal, is_playing, is_fallen,
)


class BrainNode(Node):
    """Main decision-making node for Booster K1 soccer."""

    def __init__(self):
        super().__init__('brain_node')

        # Parameters
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('default_role', 'striker')
        self.declare_parameter('team_color', 'blue')
        self.declare_parameter('tick_rate_hz', 30.0)

        self.robot_id = self.get_parameter('robot_id').value
        self.default_role = self.get_parameter('default_role').value
        self.team_color = self.get_parameter('team_color').value
        self.tick_rate = self.get_parameter('tick_rate_hz').value

        # Subscribers
        self.ball_sub = self.create_subscription(
            BallDetectionArray, '/vision/balls', self.ball_callback, 10)
        self.field_sub = self.create_subscription(
            FieldDetection, '/vision/field', self.field_callback, 10)
        self.robot_sub = self.create_subscription(
            RobotDetection, '/vision/robots', self.robot_callback, 10)
        self.game_sub = self.create_subscription(
            GameState, '/game/state', self.game_callback, 10)
        self.team_sub = self.create_subscription(
            TeamCommand, '/team/command', self.team_callback, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(
            Float32MultiArray, '/brain/motion_command', 10)
        self.state_pub = self.create_publisher(
            RobotState, '/brain/robot_state', 10)
        self.debug_pub = self.create_publisher(
            String, '/brain/debug/behavior_status', 10)

        # State
        self.ball_position = None       # (x, y, z) in robot frame
        self.ball_world = None          # (x, y, z) in world frame
        self.field_info = None
        self.robot_detections = []
        self.game_state = GameState()
        self.game_state.game_state = GameState.STATE_INITIAL

        # Robot pose estimate
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.is_robot_fallen = False

        # Role and behavior tree
        self.current_role = self.default_role
        self.behavior_tree = ROLE_TREE_BUILDERS[self.current_role]()

        # Team info
        self.teammate_states = {}  # id -> RobotState
        self.is_blue = True

        # Timer for behavior tree tick
        self.timer = self.create_timer(
            1.0 / self.tick_rate, self.behavior_tick)

        self.get_logger().info(
            f'BrainNode initialized. Robot {self.robot_id}, '
            f'Role: {self.current_role}, Team: {self.team_color}')

    # ── Callbacks ───────────────────────────────────────────────

    def ball_callback(self, msg: BallDetectionArray):
        """Update ball position from vision."""
        if msg.detections:
            det = msg.detections[0]  # Use highest confidence detection
            self.ball_position = (det.x, det.y, det.z)

            # Convert to world frame (if we had TF)
            # For now, assume robot frame = world frame approximation
            self.ball_world = (
                self.robot_x + det.x,
                self.robot_y + det.z,
                0.0,  # Z is up
            )
        else:
            self.ball_position = None
            self.ball_world = None

    def field_callback(self, msg: FieldDetection):
        """Update field information."""
        self.field_info = msg

    def robot_callback(self, msg: RobotDetection):
        """Track detected robots."""
        self.robot_detections.append(msg)

    def game_callback(self, msg: GameState):
        """Update game state."""
        self.game_state = msg
        self.is_blue = msg.is_blue

    def team_callback(self, msg: TeamCommand):
        """Process team commands."""
        if msg.command == TeamCommand.CMD_IDLE:
            return

        # Process team coordination commands
        if msg.command == TeamCommand.CMD_GO_TO:
            # Move to target position
            pass

    # ── Behavior Tree Tick ─────────────────────────────────────

    def behavior_tick(self):
        """Main behavior tree execution loop (called at tick_rate Hz)."""
        # Build blackboard from current state
        blackboard = self._build_blackboard()

        # Tick the behavior tree
        status = self.behavior_tree.tick(blackboard)

        # Execute any commands set by the behavior tree
        self._execute_commands(blackboard)

        # Publish debug info
        self._publish_debug(status, blackboard)

        # Publish robot state
        self._publish_robot_state()

    def _build_blackboard(self) -> dict:
        """Build blackboard dictionary from current sensor/state data."""
        # Determine game state string
        state_map = {
            GameState.STATE_INITIAL: 'initial',
            GameState.STATE_READY: 'ready',
            GameState.STATE_SET: 'set',
            GameState.STATE_PLAYING: 'playing',
            GameState.STATE_FINISHED: 'finished',
        }
        game_state_str = state_map.get(
            self.game_state.game_state, 'initial')

        # Calculate goal direction based on team
        if self.is_blue:
            goal_direction = 0.0   # Attack toward +X
            own_goal = (0.0, -3.0)
            opp_goal = (4.5, 0.0)
        else:
            goal_direction = 180.0  # Attack toward -X
            own_goal = (0.0, 3.0)
            opp_goal = (-4.5, 0.0)

        # Home position based on role
        home_positions = {
            'striker': (1.5, 0.0),
            'defender': (-1.5, 0.0),
            'goalkeeper': (-3.0, 0.0),
            'supporter': (0.0, 0.0),
        }

        return {
            # Ball info
            'ball_position': self.ball_position,
            'ball_world': self.ball_world,
            'ball_visible': self.ball_position is not None,
            'my_ball_distance': (
                np.linalg.norm(self.ball_position)
                if self.ball_position else float('inf')
            ),

            # Robot state
            'robot_position': (self.robot_x, self.robot_y),
            'robot_yaw': self.robot_yaw,
            'is_fallen': self.is_robot_fallen,
            'robot_id': self.robot_id,

            # Game state
            'game_state': game_state_str,
            'is_playing': game_state_str == 'playing',
            'is_blue': self.is_blue,

            # Field
            'goal_direction': goal_direction,
            'own_goal_position': own_goal,
            'opp_goal_position': opp_goal,
            'field_info': self.field_info,

            # Role
            'role': self.current_role,
            'home_position': home_positions[self.current_role],

            # Team
            'teammate_ball_distances': [],
            'teammates': self.teammate_states,

            # Commands (filled by behavior tree actions)
            'walk_command': None,
            'kick_command': None,
            'motion_command': None,
        }

    def _execute_commands(self, blackboard: dict):
        """Execute motion commands set by the behavior tree."""
        walk_cmd = blackboard.get('walk_command')
        kick_cmd = blackboard.get('kick_command')
        motion_cmd = blackboard.get('motion_command')

        # Publish as Float32MultiArray: [cmd_type, param1, param2, param3, ...]
        cmd_msg = Float32MultiArray()

        if motion_cmd == 'get_up':
            cmd_msg.data = [1.0, 0.0, 0.0, 0.0, 0.0]  # type=get_up
        elif kick_cmd:
            cmd_msg.data = [
                2.0,  # type=kick
                kick_cmd.get('power', 0.8),
                kick_cmd.get('direction', 0.0),
                0.0, 0.0,
            ]
        elif walk_cmd:
            if walk_cmd['type'] == 'approach_ball':
                cmd_msg.data = [
                    3.0,  # type=walk_to_target
                    walk_cmd['target_x'],
                    walk_cmd['target_y'],
                    walk_cmd['target_theta'],
                    0.0,
                ]
            elif walk_cmd['type'] == 'go_to':
                cmd_msg.data = [
                    4.0,  # type=go_to_position
                    walk_cmd['target_x'],
                    walk_cmd['target_y'],
                    walk_cmd['target_theta'],
                    0.0,
                ]
            elif walk_cmd['type'] == 'rotate':
                cmd_msg.data = [
                    5.0,  # type=rotate
                    walk_cmd.get('angular_velocity', 0.5),
                    0.0, 0.0, 0.0,
                ]
        else:
            # No command - stand still
            cmd_msg.data = [0.0, 0.0, 0.0, 0.0, 0.0]

        self.cmd_pub.publish(cmd_msg)

    def _publish_debug(self, status: NodeStatus, blackboard: dict):
        """Publish debug information."""
        status_str = status.name
        debug_msg = String()
        debug_msg.data = (
            f'Role: {self.current_role} | '
            f'BT: {status_str} | '
            f'Ball: {"visible" if blackboard["ball_visible"] else "lost"} | '
            f'Game: {blackboard["game_state"]}'
        )
        self.debug_pub.publish(debug_msg)

    def _publish_robot_state(self):
        """Publish current robot state for team communication."""
        state = RobotState()
        state.header.stamp = self.get_clock().now().to_msg()
        state.robot_id = self.robot_id
        state.field_x = self.robot_x
        state.field_y = self.robot_y
        state.field_theta = self.robot_yaw
        state.is_fallen = self.is_robot_fallen

        # Map role string to enum
        role_map = {
            'striker': RobotState.ROLE_STRIKER,
            'defender': RobotState.ROLE_DEFENDER,
            'goalkeeper': RobotState.ROLE_GOALKEEPER,
            'supporter': RobotState.ROLE_SUPPORTER,
        }
        state.role = role_map.get(
            self.current_role, RobotState.ROLE_UNASSIGNED)

        self.state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = BrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
