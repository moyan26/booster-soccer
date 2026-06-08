#!/usr/bin/env python3
"""
Behavior Tree Framework for Booster K1 RoboCup Soccer

Implements a lightweight behavior tree engine for robot soccer decisions.
Nodes are organized as:
  - Sequence: runs children in order until one fails
  - Selector (Fallback): runs children until one succeeds
  - Parallel: runs all children concurrently
  - Condition: checks a condition
  - Action: executes a robot action

Tree structure for Striker:
  Selector
  ├── Sequence (Attack)
  │   ├── Condition: ball_visible
  │   ├── Action: approach_ball
  │   └── Action: kick_to_goal
  ├── Sequence (Search)
  │   ├── Action: scan_for_ball
  │   └── Action: move_to_search_position
  └── Action: return_to_position
"""

from enum import Enum
from typing import List, Optional, Callable, Any
import time


class NodeStatus(Enum):
    SUCCESS = 0
    FAILURE = 1
    RUNNING = 2


class BehaviorNode:
    """Base class for all behavior tree nodes."""

    def __init__(self, name: str):
        self.name = name
        self.status = NodeStatus.RUNNING

    def tick(self, blackboard: dict) -> NodeStatus:
        """Execute one tick of the node. Override in subclasses."""
        raise NotImplementedError

    def reset(self):
        """Reset node state."""
        self.status = NodeStatus.RUNNING


class Sequence(BehaviorNode):
    """Runs children in order. Fails if any child fails.
    Succeeds if all children succeed."""

    def __init__(self, name: str, children: List[BehaviorNode]):
        super().__init__(name)
        self.children = children
        self.current_index = 0

    def tick(self, blackboard: dict) -> NodeStatus:
        while self.current_index < len(self.children):
            child = self.children[self.current_index]
            status = child.tick(blackboard)

            if status == NodeStatus.FAILURE:
                self.reset()
                self.status = NodeStatus.FAILURE
                return NodeStatus.FAILURE

            if status == NodeStatus.RUNNING:
                self.status = NodeStatus.RUNNING
                return NodeStatus.RUNNING

            if status == NodeStatus.SUCCESS:
                self.current_index += 1

        self.reset()
        self.status = NodeStatus.SUCCESS
        return NodeStatus.SUCCESS

    def reset(self):
        super().reset()
        self.current_index = 0
        for child in self.children:
            child.reset()


class Selector(BehaviorNode):
    """Runs children in order. Succeeds if any child succeeds.
    Fails if all children fail (fallback behavior)."""

    def __init__(self, name: str, children: List[BehaviorNode]):
        super().__init__(name)
        self.children = children

    def tick(self, blackboard: dict) -> NodeStatus:
        for child in self.children:
            status = child.tick(blackboard)

            if status == NodeStatus.SUCCESS:
                self.reset()
                self.status = NodeStatus.SUCCESS
                return NodeStatus.SUCCESS

            if status == NodeStatus.RUNNING:
                self.status = NodeStatus.RUNNING
                return NodeStatus.RUNNING

        self.reset()
        self.status = NodeStatus.FAILURE
        return NodeStatus.FAILURE

    def reset(self):
        super().reset()
        for child in self.children:
            child.reset()


class Condition(BehaviorNode):
    """Checks a condition function. Returns SUCCESS if true, FAILURE if false."""

    def __init__(self, name: str, condition_fn: Callable[[dict], bool]):
        super().__init__(name)
        self.condition_fn = condition_fn

    def tick(self, blackboard: dict) -> NodeStatus:
        if self.condition_fn(blackboard):
            self.status = NodeStatus.SUCCESS
            return NodeStatus.SUCCESS
        self.status = NodeStatus.FAILURE
        return NodeStatus.FAILURE


class Action(BehaviorNode):
    """Executes an action function. Returns RUNNING while executing,
    SUCCESS when done."""

    def __init__(self, name: str,
                 action_fn: Callable[[dict], NodeStatus],
                 timeout_sec: float = 5.0):
        super().__init__(name)
        self.action_fn = action_fn
        self.timeout = timeout_sec
        self.start_time = None

    def tick(self, blackboard: dict) -> NodeStatus:
        if self.start_time is None:
            self.start_time = time.time()

        # Check timeout
        if time.time() - self.start_time > self.timeout:
            self.reset()
            self.status = NodeStatus.FAILURE
            return NodeStatus.FAILURE

        status = self.action_fn(blackboard)
        self.status = status
        return status

    def reset(self):
        super().reset()
        self.start_time = None


class BehaviorTree:
    """Main behavior tree wrapper."""

    def __init__(self, root: BehaviorNode, name: str = "BehaviorTree"):
        self.root = root
        self.name = name
        self.blackboard = {}
        self.tick_count = 0
        self.tick_rate_hz = 30

    def tick(self, blackboard: Optional[dict] = None) -> NodeStatus:
        """Execute one tick of the tree."""
        if blackboard is not None:
            self.blackboard = blackboard

        self.tick_count += 1
        return self.root.tick(self.blackboard)

    def reset(self):
        """Reset the entire tree."""
        self.root.reset()
        self.blackboard = {}
        self.tick_count = 0


# ── Soccer-specific condition functions ──────────────────────────

def ball_visible(bb: dict) -> bool:
    """Check if ball is currently detected."""
    return bb.get('ball_position') is not None


def ball_near(bb: dict, threshold: float = 0.5) -> bool:
    """Check if ball is within threshold distance (meters)."""
    ball_pos = bb.get('ball_position')
    if ball_pos is None:
        return False
    dist = (ball_pos[0]**2 + ball_pos[1]**2 + ball_pos[2]**2)**0.5
    return dist < threshold


def ball_in_kick_range(bb: dict, threshold: float = 0.15) -> bool:
    """Check if ball is close enough to kick."""
    ball_pos = bb.get('ball_position')
    if ball_pos is None:
        return False
    dist = (ball_pos[0]**2 + ball_pos[2]**2)**0.5
    return dist < threshold


def facing_goal(bb: dict, tolerance_deg: float = 30.0) -> bool:
    """Check if robot is facing the opponent goal."""
    robot_yaw = bb.get('robot_yaw', 0.0)
    goal_direction = bb.get('goal_direction', 0.0)
    diff = abs(robot_yaw - goal_direction)
    diff = min(diff, 360.0 - diff)
    return diff < tolerance_deg


def is_playing(bb: dict) -> bool:
    """Check if game is in playing state."""
    return bb.get('game_state') == 'playing'


def is_fallen(bb: dict) -> bool:
    """Check if robot has fallen."""
    return bb.get('is_fallen', False)


def teammate_closer_to_ball(bb: dict) -> bool:
    """Check if a teammate is closer to the ball."""
    my_dist = bb.get('my_ball_distance', float('inf'))
    team_dists = bb.get('teammate_ball_distances', [])
    for d in team_dists:
        if d < my_dist:
            return True
    return False


# ── Soccer-specific action functions ─────────────────────────────

def action_approach_ball(bb: dict) -> NodeStatus:
    """Command the robot to walk toward the ball."""
    ball_pos = bb.get('ball_position')
    if ball_pos is None:
        return NodeStatus.FAILURE

    # Set walk command in blackboard (consumed by motion node)
    bb['walk_command'] = {
        'type': 'approach_ball',
        'target_x': ball_pos[0],
        'target_y': ball_pos[1],
        'target_theta': 0.0,
    }

    # Check if within kick range
    dist = (ball_pos[0]**2 + ball_pos[2]**2)**0.5
    if dist < 0.15:
        return NodeStatus.SUCCESS

    return NodeStatus.RUNNING


def action_kick(bb: dict, power: float = 0.8) -> NodeStatus:
    """Execute a kick toward the goal."""
    bb['kick_command'] = {
        'type': 'kick',
        'power': power,
        'direction': bb.get('goal_direction', 0.0),
    }
    # Kick is a one-shot action
    bb['kick_command'] = None  # Reset after sending
    return NodeStatus.SUCCESS


def action_scan_for_ball(bb: dict) -> NodeStatus:
    """Rotate in place to search for the ball."""
    bb['walk_command'] = {
        'type': 'rotate',
        'angular_velocity': 0.5,  # rad/s
    }
    # Keep scanning until ball is found
    if bb.get('ball_position') is not None:
        bb['walk_command'] = None
        return NodeStatus.SUCCESS
    return NodeStatus.RUNNING


def action_get_up(bb: dict) -> NodeStatus:
    """Execute get-up routine."""
    bb['motion_command'] = 'get_up'
    if not bb.get('is_fallen', False):
        return NodeStatus.SUCCESS
    return NodeStatus.RUNNING


def action_return_to_position(bb: dict) -> NodeStatus:
    """Return to home position based on role."""
    home_pos = bb.get('home_position', (0.0, 0.0))
    bb['walk_command'] = {
        'type': 'go_to',
        'target_x': home_pos[0],
        'target_y': home_pos[1],
        'target_theta': bb.get('goal_direction', 0.0),
    }
    robot_pos = bb.get('robot_position', (0.0, 0.0))
    dist = ((robot_pos[0] - home_pos[0])**2 +
            (robot_pos[1] - home_pos[1])**2)**0.5
    if dist < 0.1:
        return NodeStatus.SUCCESS
    return NodeStatus.RUNNING


def action_defend_goal(bb: dict) -> NodeStatus:
    """Position between ball and own goal."""
    ball_pos = bb.get('ball_position', (0.0, 0.0, 0.0))
    own_goal = bb.get('own_goal_position', (0.0, -3.0))
    # Interpolate position between ball and goal
    ratio = 0.3  # Stay closer to goal
    defend_x = own_goal[0] + ratio * (ball_pos[0] - own_goal[0])
    defend_y = own_goal[1] + ratio * (ball_pos[2] - own_goal[1])

    bb['walk_command'] = {
        'type': 'go_to',
        'target_x': defend_x,
        'target_y': defend_y,
        'target_theta': bb.get('goal_direction', 0.0),
    }
    return NodeStatus.RUNNING


# ── Pre-built behavior trees per role ────────────────────────────

def build_striker_tree() -> BehaviorTree:
    """Build behavior tree for striker role."""
    root = Selector("StrikerRoot", [
        # Priority 1: Get up if fallen
        Sequence("GetUp", [
            Condition("is_fallen?", is_fallen),
            Action("get_up", action_get_up),
        ]),
        # Priority 2: Attack the ball
        Sequence("Attack", [
            Condition("ball_visible?", ball_visible),
            Condition("is_playing?", is_playing),
            Action("approach_ball", action_approach_ball, timeout_sec=10.0),
            Action("kick", lambda bb: action_kick(bb, power=0.9)),
        ]),
        # Priority 3: Search for ball
        Sequence("Search", [
            Condition("is_playing?", is_playing),
            Action("scan_for_ball", action_scan_for_ball, timeout_sec=3.0),
        ]),
        # Default: Return to position
        Action("return_to_position", lambda bb: action_return_to_position(bb)),
    ])
    return BehaviorTree(root, "StrikerTree")


def build_defender_tree() -> BehaviorTree:
    """Build behavior tree for defender role."""
    root = Selector("DefenderRoot", [
        Sequence("GetUp", [
            Condition("is_fallen?", is_fallen),
            Action("get_up", action_get_up),
        ]),
        Sequence("ClearBall", [
            Condition("ball_near?", lambda bb: ball_near(bb, 0.5)),
            Condition("is_playing?", is_playing),
            Action("approach_ball", action_approach_ball, timeout_sec=5.0),
            Action("kick_away", lambda bb: action_kick(bb, power=1.0)),
        ]),
        Sequence("Defend", [
            Condition("is_playing?", is_playing),
            Action("defend_goal", action_defend_goal),
        ]),
        Action("return_to_position", lambda bb: action_return_to_position(bb)),
    ])
    return BehaviorTree(root, "DefenderTree")


def build_goalkeeper_tree() -> BehaviorTree:
    """Build behavior tree for goalkeeper role."""
    root = Selector("GoalkeeperRoot", [
        Sequence("GetUp", [
            Condition("is_fallen?", is_fallen),
            Action("get_up", action_get_up),
        ]),
        Sequence("SaveGoal", [
            Condition("ball_near?", lambda bb: ball_near(bb, 1.0)),
            Action("dive_to_ball", lambda bb: NodeStatus.RUNNING,
                   timeout_sec=2.0),
        ]),
        Action("defend_goal", action_defend_goal),
    ])
    return BehaviorTree(root, "GoalkeeperTree")


def build_supporter_tree() -> BehaviorTree:
    """Build behavior tree for supporter (midfield) role."""
    root = Selector("SupporterRoot", [
        Sequence("GetUp", [
            Condition("is_fallen?", is_fallen),
            Action("get_up", action_get_up),
        ]),
        Sequence("Support", [
            Condition("ball_visible?", ball_visible),
            Condition("is_playing?", is_playing),
            Action("approach_ball", action_approach_ball, timeout_sec=8.0),
            Action("pass", lambda bb: action_kick(bb, power=0.5)),
        ]),
        Action("return_to_position", lambda bb: action_return_to_position(bb)),
    ])
    return BehaviorTree(root, "SupporterTree")


ROLE_TREE_BUILDERS = {
    'striker': build_striker_tree,
    'defender': build_defender_tree,
    'goalkeeper': build_goalkeeper_tree,
    'supporter': build_supporter_tree,
}
