#!/usr/bin/env python3
"""
Team Bridge Node for Booster K1

Provides inter-robot communication for multi-robot coordination.
Uses ROS2 DDS for automatic discovery and topic-based communication.

Each robot publishes its state and receives teammates' states.
Strategy decisions (role assignments, coordination) are shared.

Publishes:
  - /team/teammates (RobotState) - own state for others
  - /team/command (TeamCommand) - coordination commands
  - /team/heartbeat (String) - keepalive
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

import json
import time

from booster_msgs.msg import RobotState, TeamCommand
from std_msgs.msg import String


class TeamBridge(Node):
    """Team communication bridge for multi-robot coordination."""

    def __init__(self):
        super().__init__('team_bridge')

        # Parameters
        self.declare_parameter('robot_id', 1)
        self.declare_parameter('team_size', 4)
        self.declare_parameter('heartbeat_interval_sec', 1.0)
        self.declare_parameter('teammate_timeout_sec', 3.0)

        self.robot_id = self.get_parameter('robot_id').value
        self.team_size = self.get_parameter('team_size').value
        self.heartbeat_interval = self.get_parameter(
            'heartbeat_interval_sec').value
        self.teammate_timeout = self.get_parameter(
            'teammate_timeout_sec').value

        # QoS for team communication (reliable, transient local)
        team_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Publisher for own state
        self.state_pub = self.create_publisher(
            RobotState, '/team/teammates', team_qos)

        # Subscriber for teammates' states
        self.state_sub = self.create_subscription(
            RobotState, '/team/teammates',
            self.teammate_callback, team_qos)

        # Team commands
        self.cmd_pub = self.create_publisher(
            TeamCommand, '/team/command', team_qos)
        self.cmd_sub = self.create_subscription(
            TeamCommand, '/team/command',
            self.command_callback, team_qos)

        # Heartbeat
        self.hb_pub = self.create_publisher(
            String, '/team/heartbeat', 10)
        self.hb_sub = self.create_subscription(
            String, '/team/heartbeat',
            self.heartbeat_callback, 10)

        # State tracking
        self.teammates = {}        # robot_id -> RobotState
        self.last_seen = {}        # robot_id -> timestamp
        self.pending_commands = [] # queue of received team commands
        self.my_state = RobotState()
        self.my_state.robot_id = self.robot_id

        # Timers
        self.heartbeat_timer = self.create_timer(
            self.heartbeat_interval, self.send_heartbeat)
        self.timeout_timer = self.create_timer(
            1.0, self.check_timeouts)

        self.get_logger().info(
            f'TeamBridge initialized. Robot ID: {self.robot_id}')

    def update_my_state(self, state: RobotState):
        """Update own robot state and publish to teammates."""
        self.my_state = state
        self.state_pub.publish(state)

    def teammate_callback(self, msg: RobotState):
        """Receive a teammate's state update."""
        if msg.robot_id == self.robot_id:
            return  # Ignore own messages

        self.teammates[msg.robot_id] = msg
        self.last_seen[msg.robot_id] = time.time()

        self.get_logger().debug(
            f'Teammate {msg.robot_id}: role={msg.role}, '
            f'pos=({msg.field_x:.2f}, {msg.field_y:.2f})',
            throttle_duration_sec=2.0)

    def command_callback(self, msg: TeamCommand):
        """Receive a team coordination command."""
        if msg.sender_id == self.robot_id:
            return

        self.pending_commands.append(msg)
        self.get_logger().info(
            f'Received command {msg.command} from robot {msg.sender_id}')

    def heartbeat_callback(self, msg: String):
        """Receive heartbeat from teammate."""
        try:
            data = json.loads(msg.data)
            rid = data.get('robot_id', 0)
            if rid != self.robot_id:
                self.last_seen[rid] = time.time()
        except json.JSONDecodeError:
            pass

    def send_heartbeat(self):
        """Send heartbeat to indicate this robot is alive."""
        hb_msg = String()
        hb_msg.data = json.dumps({
            'robot_id': self.robot_id,
            'timestamp': time.time(),
            'role': self.my_state.role if self.my_state else 0,
        })
        self.hb_pub.publish(hb_msg)

    def check_timeouts(self):
        """Check for timed-out teammates and remove them."""
        now = time.time()
        timed_out = []
        for rid, last_time in self.last_seen.items():
            if now - last_time > self.teammate_timeout:
                timed_out.append(rid)

        for rid in timed_out:
            self.get_logger().warn(
                f'Teammate {rid} timed out ({self.teammate_timeout}s)')
            self.teammates.pop(rid, None)
            self.last_seen.pop(rid, None)

    def get_active_teammates(self) -> list:
        """Get list of currently active teammates."""
        return [
            self.teammates[rid]
            for rid in self.teammates
            if rid in self.last_seen and
            (time.time() - self.last_seen[rid]) < self.teammate_timeout
        ]

    def get_teammate_positions(self) -> dict:
        """Get positions of active teammates."""
        return {
            rid: (state.field_x, state.field_y, state.field_theta)
            for rid, state in self.teammates.items()
            if rid in self.last_seen and
            (time.time() - self.last_seen[rid]) < self.teammate_timeout
        }

    def send_command(self, target_id: int, command: int,
                     target_x: float = 0.0, target_y: float = 0.0,
                     target_theta: float = 0.0):
        """Send a coordination command to a specific teammate."""
        cmd = TeamCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.command = command
        cmd.sender_id = self.robot_id
        cmd.target_x = target_x
        cmd.target_y = target_y
        cmd.target_theta = target_theta
        self.cmd_pub.publish(cmd)

    def get_pending_commands(self) -> list:
        """Get and clear pending commands."""
        cmds = self.pending_commands
        self.pending_commands = []
        return cmds


def main(args=None):
    rclpy.init(args=args)
    node = TeamBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
