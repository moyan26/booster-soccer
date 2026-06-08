#!/usr/bin/env python3
"""
Game Controller Interface for Booster K1

Receives and parses RoboCup GameController messages (via UDP multicast or ROS2).
Converts referee signals into standardized GameState messages.

RoboCup GameController protocol:
- UDP multicast on 224.0.0.1:3838
- Returns JSON-structured game data
- Includes: game phase, scores, penalties, time remaining

Subscribes (optional):
  - /gc/receiver (String) - raw GameController JSON messages

Publishes:
  - /game/state (GameState)
  - /game/events (String)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import json
import socket
import struct
import threading

from booster_msgs.msg import GameState
from std_msgs.msg import String


class GameController(Node):
    """Interface for RoboCup GameController referee box."""

    # RoboCup GameController multicast
    GC_MULTICAST_GROUP = '224.0.0.1'
    GC_PORT = 3838

    def __init__(self):
        super().__init__('game_controller')

        # Parameters
        self.declare_parameter('team_number', 1)
        self.declare_parameter('robot_number', 1)
        self.declare_parameter('use_multicast', True)
        self.declare_parameter('gc_multicast_group', '224.0.0.1')
        self.declare_parameter('gc_port', 3838)

        self.team_number = self.get_parameter('team_number').value
        self.robot_number = self.get_parameter('robot_number').value
        self.use_multicast = self.get_parameter('use_multicast').value
        gc_group = self.get_parameter('gc_multicast_group').value
        gc_port = self.get_parameter('gc_port').value

        # Publisher
        self.state_pub = self.create_publisher(
            GameState, '/game/state', 10)
        self.event_pub = self.create_publisher(
            String, '/game/events', 10)

        # State tracking
        self.current_state = GameState()
        self.current_state.game_state = GameState.STATE_INITIAL
        self.previous_secondary = GameState.SECONDARY_NORMAL

        # Start GC listener
        if self.use_multicast:
            self._start_gc_listener(gc_group, gc_port)
            self.get_logger().info(
                f'Listening for GameController on {gc_group}:{gc_port}')
        else:
            self.get_logger().info(
                'Multicast disabled. Waiting for /gc/receiver messages.')

    def _start_gc_listener(self, group: str, port: int):
        """Start UDP multicast listener in background thread."""
        self.gc_thread = threading.Thread(
            target=self._gc_listener_loop,
            args=(group, port),
            daemon=True,
        )
        self.gc_thread.start()

    def _gc_listener_loop(self, group: str, port: int):
        """Background thread that receives GameController UDP packets."""
        try:
            sock = socket.socket(
                socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind(('', port))

            mreq = struct.pack('4sl', socket.inet_aton(group),
                               socket.INADDR_ANY)
            sock.setsockopt(
                socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
            sock.settimeout(1.0)

            while rclpy.ok():
                try:
                    data, addr = sock.recvfrom(4096)
                    self._parse_gc_message(data.decode('utf-8'))
                except socket.timeout:
                    continue
                except Exception as e:
                    self.get_logger().warn(
                        f'GC receive error: {e}', throttle_duration_sec=5.0)

        except Exception as e:
            self.get_logger().error(f'GC listener failed: {e}')

    def _parse_gc_message(self, raw_data: str):
        """Parse a GameController JSON message and publish GameState."""
        try:
            # RoboCup GameController returns JSON, but format varies.
            # Try to parse and extract key fields.
            data = json.loads(raw_data)

            game_state = GameState()
            game_state.header.stamp = self.get_clock().now().to_msg()

            # Extract game phase (field names vary by GC version)
            state = data.get('state', data.get('gameState', 0))
            secondary = data.get('secondaryState', 0)

            # Map RoboCup states to our enum
            # 0=INITIAL, 1=READY, 2=SET, 3=PLAYING, 4=FINISHED
            state_map = {
                0: GameState.STATE_INITIAL,
                1: GameState.STATE_READY,
                2: GameState.STATE_SET,
                3: GameState.STATE_PLAYING,
                4: GameState.STATE_FINISHED,
            }
            game_state.game_state = state_map.get(
                state, GameState.STATE_INITIAL)

            # Secondary state
            secondary_map = {
                0: GameState.SECONDARY_NORMAL,
                1: GameState.SECONDARY_PENALTYSHOOT,
                2: GameState.SECONDARY_OVERTIME,
                3: GameState.SECONDARY_TIMEOUT,
            }
            game_state.secondary_state = secondary_map.get(
                secondary, GameState.SECONDARY_NORMAL)

            # Determine team color from team number
            # KidSize: first team in config is usually blue
            teams = data.get('team', [])
            for team_info in teams:
                t_num = team_info.get('teamNumber', 0)
                t_color = team_info.get('teamColor', '')
                if t_num == self.team_number:
                    game_state.is_blue = (t_color == 'blue' or
                                          t_color == 'Blue' or
                                          t_color == 'BLUE')
                    game_state.our_score = team_info.get('score', 0)
                else:
                    game_state.opponent_score = team_info.get('score', 0)

            # Time and half
            game_state.time_remaining = data.get(
                'secsRemaining', data.get('secondaryTime', 600))
            game_state.half = 0 if data.get(
                'firstHalf', 1) == 1 else 1

            # Detect state transitions for events
            if (game_state.secondary_state != self.previous_secondary and
                    self.previous_secondary != GameState.SECONDARY_NORMAL):
                event_msg = String()
                event_msg.data = (
                    f'Secondary state change: {self.previous_secondary} '
                    f'-> {game_state.secondary_state}'
                )
                self.event_pub.publish(event_msg)

            self.previous_secondary = game_state.secondary_state
            self.current_state = game_state

            self.state_pub.publish(game_state)

        except json.JSONDecodeError:
            self.get_logger().warn(
                'Invalid GC JSON', throttle_duration_sec=10.0)
        except Exception as e:
            self.get_logger().warn(
                f'GC parse error: {e}', throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = GameController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
