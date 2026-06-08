#!/usr/bin/env python3
"""
Strategy Manager Node for Booster K1

Manages high-level team strategy including:
- Dynamic role assignment based on ball position and teammate states
- Formation management (attack/defense transitions)
- Set piece execution (kickoff, penalties, free kicks)

Subscribes to:
  - /vision/balls (BallDetectionArray)
  - /game/state (GameState)
  - /brain/robot_state (RobotState) - from all teammates

Publishes:
  - /team/command (TeamCommand)
  - /team/strategy (String)
"""

import rclpy
from rclpy.node import Node
import numpy as np

from booster_msgs.msg import (
    BallDetectionArray,
    GameState,
    TeamCommand,
    RobotState,
)
from std_msgs.msg import String


class StrategyManager(Node):
    """Manages team-level strategy and role assignments."""

    def __init__(self):
        super().__init__('strategy_manager')

        # Parameters
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('num_robots', 4)
        self.declare_parameter('formation', '2-1')  # 2 forwards, 1 defender + GK
        self.declare_parameter('aggressiveness', 0.7)  # 0=defensive, 1=aggressive

        self.robot_id = self.get_parameter('robot_id').value
        self.num_robots = self.get_parameter('num_robots').value
        self.formation = self.get_parameter('formation').value
        self.aggressiveness = self.get_parameter('aggressiveness').value

        # Subscribers
        self.ball_sub = self.create_subscription(
            BallDetectionArray, '/vision/balls',
            self.ball_callback, 10)
        self.game_sub = self.create_subscription(
            GameState, '/game/state',
            self.game_callback, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(
            TeamCommand, '/team/command', 10)
        self.strategy_pub = self.create_publisher(
            String, '/team/strategy', 10)

        # State
        self.ball_world = None
        self.game_state = GameState()
        self.teammates = {}  # robot_id -> RobotState
        self.my_state = None
        self.roles = {}  # robot_id -> role_name

        # Strategy state
        self.current_phase = 'neutral'  # attack, defense, neutral
        self.possession_team = None

        self.get_logger().info('StrategyManager initialized.')

    def ball_callback(self, msg: BallDetectionArray):
        """Update ball position."""
        if msg.detections:
            det = msg.detections[0]
            self.ball_world = (det.x, det.y, det.z)
        else:
            self.ball_world = None

    def game_callback(self, msg: GameState):
        """Update game state."""
        prev_state = self.game_state.game_state
        self.game_state = msg

        # Trigger set piece strategies on state transitions
        if msg.game_state == GameState.STATE_READY and \
           prev_state != GameState.STATE_READY:
            self._handle_kickoff()

    def update_teammate(self, state: RobotState):
        """Update a teammate's state."""
        self.teammates[state.robot_id] = state

    def update_my_state(self, state: RobotState):
        """Update own robot state."""
        self.my_state = state

    def assign_roles(self):
        """Dynamically assign roles based on ball position and positioning."""
        if self.ball_world is None:
            # No ball visible - keep current roles
            return

        ball_x, ball_y, _ = self.ball_world

        # Determine which half the ball is in
        if self.game_state.is_blue:
            attacking_half = ball_x > 0
        else:
            attacking_half = ball_x < 0

        # Phase determination
        if attacking_half and self.aggressiveness > 0.4:
            self.current_phase = 'attack'
        else:
            self.current_phase = 'defense'

        # Sort robots by distance to ball
        distances = []
        for rid, state in self.teammates.items():
            dist = np.sqrt(
                (state.field_x - ball_x)**2 +
                (state.field_y - ball_y)**2
            )
            distances.append((rid, dist))

        distances.sort(key=lambda x: x[1])

        # Role assignment
        new_roles = {}

        if self.current_phase == 'attack':
            # Closest robot = striker, next = supporter, rest = defender
            for i, (rid, _) in enumerate(distances):
                if i == 0:
                    new_roles[rid] = 'striker'
                elif i == 1:
                    new_roles[rid] = 'supporter'
                else:
                    new_roles[rid] = 'defender'
        else:
            # Defense: striker = closest, everyone else defends
            for i, (rid, _) in enumerate(distances):
                if i == 0:
                    new_roles[rid] = 'striker'
                else:
                    new_roles[rid] = 'defender'

        # Always keep highest-ID robot as goalkeeper
        gk_id = max(self.teammates.keys()) if self.teammates else self.robot_id
        new_roles[gk_id] = 'goalkeeper'

        self.roles = new_roles

        # Publish role assignments via team commands
        for rid, role in new_roles.items():
            if rid == self.robot_id:
                continue  # Don't send to self

            cmd = TeamCommand()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.command = TeamCommand.CMD_IDLE
            cmd.sender_id = self.robot_id
            # Encode role info into command parameters
            role_directions = {
                'striker': 1.0,
                'defender': 2.0,
                'goalkeeper': 3.0,
                'supporter': 4.0,
            }
            cmd.target_x = role_directions.get(role, 0.0)
            self.cmd_pub.publish(cmd)

    def _handle_kickoff(self):
        """Execute kickoff strategy."""
        self.get_logger().info('Kickoff! Assigning kickoff formation.')

        # During kickoff, striker moves to center, others to their half
        for rid in self.teammates:
            cmd = TeamCommand()
            cmd.header.stamp = self.get_clock().now().to_msg()
            cmd.command = TeamCommand.CMD_GO_TO
            cmd.sender_id = self.robot_id

            if rid == min(self.teammates.keys()):
                # Striker goes to center circle
                cmd.target_x = 0.0
                cmd.target_y = 0.0
            else:
                # Others stay in their half
                cmd.target_x = -1.5
                cmd.target_y = 0.0

            self.cmd_pub.publish(cmd)

    def get_role(self, robot_id: int) -> str:
        """Get role for a specific robot."""
        return self.roles.get(robot_id, 'striker')

    def get_my_role(self) -> str:
        """Get own role."""
        return self.roles.get(self.robot_id, 'striker')


def main(args=None):
    rclpy.init(args=args)
    node = StrategyManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
