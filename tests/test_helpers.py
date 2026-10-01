"""
test_helpers.py — Shared utilities for the RASSOR joint command test suite.

Provides:
  - build_commands_msg()   : build a JointCommands msg from a list of specs
  - single_joint_cmd()     : shorthand for a single-joint JointCommands msg
  - wait_for_joint_rest()  : block until a joint's position stops changing
  - JointStateListener     : thin ROS 2 node that buffers /joint_states samples
"""

from __future__ import annotations
import time
from typing import List, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rassor_interfaces.msg import JointCommand, JointCommands

# ---------------------------------------------------------------------------
# Topic names — keep in sync with firmware create_entities()
# ---------------------------------------------------------------------------
TOPIC_JOINT_COMMANDS = '/joint_commands'
TOPIC_JOINT_STATES   = '/joint_states'

# ---------------------------------------------------------------------------
# Joint index constants — mirrors MCU robot_joints[]
# ---------------------------------------------------------------------------
IDX_FR_WHEEL       = 0
IDX_FL_WHEEL       = 1
IDX_RR_WHEEL       = 2
IDX_RL_WHEEL       = 3
IDX_FRONT_SHOULDER = 4
IDX_REAR_SHOULDER  = 5
IDX_FRONT_DRUM     = 6
IDX_REAR_DRUM      = 7

JOINT_NAMES = [
    'FR_WHEEL', 'FL_WHEEL', 'RR_WHEEL', 'RL_WHEEL',
    'Front Shoulder', 'Rear Shoulder', 'Front Drum', 'Rear Drum',
]


# ---------------------------------------------------------------------------
# Message builders
# ---------------------------------------------------------------------------

def build_commands_msg(specs: List[Tuple[int, int, int, bool]]) -> JointCommands:
    """
    Build a JointCommands message from a list of (joint_id, step_freq, steps, enable) tuples.

    Args:
        specs: List of 4-tuples:
               (joint_id: int, step_frequency: int, steps: int, enable: bool)

    Returns:
        rassor_interfaces/msg/JointCommands ready to publish.
    """
    msg = JointCommands()
    for joint_id, step_frequency, steps, enable in specs:
        cmd = JointCommand()
        cmd.joint_id       = int(joint_id)
        cmd.step_frequency = int(step_frequency)
        cmd.steps          = int(steps)
        cmd.enable         = bool(enable)
        msg.commands.append(cmd)
    return msg


def single_joint_cmd(joint_id: int, step_frequency: int,
                     steps: int, enable: bool = True) -> JointCommands:
    """Convenience wrapper: build a JointCommands with exactly one joint entry."""
    return build_commands_msg([(joint_id, step_frequency, steps, enable)])


# ---------------------------------------------------------------------------
# Joint state listener node
# ---------------------------------------------------------------------------

class JointStateListener(Node):
    """
    Lightweight ROS 2 node that subscribes to /joint_states and buffers
    timestamped position samples for each joint.

    Usage::

        rclpy.init()
        listener = JointStateListener()
        # spin in background or call rclpy.spin_once() yourself
        pos = listener.position_of(joint_id)
    """

    def __init__(self) -> None:
        super().__init__('joint_state_listener')

        # Latest known positions: index → radians (None until first message)
        self._positions: List[float | None] = [None] * 8

        # Full sample history: list of (wall_time_s, [positions…])
        self._history: List[Tuple[float, List[float]]] = []

        self._subscription = self.create_subscription(
            JointState,
            TOPIC_JOINT_STATES,
            self._callback,
            qos_profile=10,
        )

    # ------------------------------------------------------------------

    def _callback(self, msg: JointState) -> None:
        now = time.monotonic()
        positions = list(msg.position)
        # Pad / trim to 8 entries for uniform access
        while len(positions) < 8:
            positions.append(0.0)
        for i in range(8):
            self._positions[i] = positions[i]
        self._history.append((now, positions[:8]))

    # ------------------------------------------------------------------

    def position_of(self, joint_id: int) -> float | None:
        """Return the most recent position (rad) of *joint_id*, or None."""
        return self._positions[joint_id]

    def history_of(self, joint_id: int) -> List[Tuple[float, float]]:
        """Return [(wall_time_s, position_rad), …] for *joint_id*."""
        return [(t, pos[joint_id]) for t, pos in self._history]

    def clear_history(self) -> None:
        """Erase all accumulated samples."""
        self._history.clear()


# ---------------------------------------------------------------------------
# Wait-for-rest helper
# ---------------------------------------------------------------------------

def wait_for_joint_rest(
    listener: JointStateListener,
    joint_id: int,
    still_threshold_rad: float = 0.005,
    still_duration_s: float    = 1.0,
    timeout_s: float           = 30.0,
    poll_hz: float             = 20.0,
) -> Tuple[bool, float]:
    """
    Spin until joint *joint_id* has not moved more than *still_threshold_rad*
    over *still_duration_s* consecutive seconds, or until *timeout_s* elapses.

    Caller must drive the ROS event loop (e.g. ``rclpy.spin_once(listener)``).

    Returns:
        (rested: bool, elapsed_s: float)
        rested=True  → joint came to rest within timeout
        rested=False → timeout expired before joint stopped
    """
    poll_period = 1.0 / poll_hz
    deadline = time.monotonic() + timeout_s
    still_since: float | None = None
    prev_pos = listener.position_of(joint_id)

    while time.monotonic() < deadline:
        rclpy.spin_once(listener.executor._nodes[0] if hasattr(listener, '_executor') else listener,
                        timeout_sec=poll_period)
        cur_pos = listener.position_of(joint_id)

        if cur_pos is None or prev_pos is None:
            prev_pos = cur_pos
            continue

        moved = abs(cur_pos - prev_pos)
        prev_pos = cur_pos

        if moved < still_threshold_rad:
            if still_since is None:
                still_since = time.monotonic()
            elif time.monotonic() - still_since >= still_duration_s:
                elapsed = timeout_s - (deadline - time.monotonic())
                return True, elapsed
        else:
            still_since = None  # reset

    return False, timeout_s
