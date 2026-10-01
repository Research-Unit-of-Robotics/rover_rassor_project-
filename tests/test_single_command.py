#!/usr/bin/env python3
"""
test_single_command.py — Publish a single JointCommand and wait for completion.

Sends exactly one command to the specified joint and then monitors /joint_states
until the joint's position stops changing (indicating the firmware finished the
motion profile), printing timing and position information along the way.

Usage:
    python3 tests/test_single_command.py [OPTIONS]

Options:
    --joint   <int>   Joint index to command (default: 0 = FR_WHEEL)
    --freq    <int>   Step frequency in Hz; sign sets direction (default: 800)
    --steps   <int>   Number of steps to execute (default: 2000)
    --timeout <float> Seconds before giving up waiting for completion (default: 30)

Examples:
    python3 tests/test_single_command.py --joint 0 --freq 800 --steps 2000
    python3 tests/test_single_command.py --joint 4 --freq -600 --steps 500
"""

from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rassor_interfaces.msg import JointCommand, JointCommands

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
TOPIC_COMMANDS   = '/joint_commands'
TOPIC_STATES     = '/joint_states'

STILL_THRESHOLD_RAD = 0.005   # position change below this is considered "at rest"
STILL_DURATION_S    = 1.5     # must be still for this long to count as done
POLL_HZ             = 20.0    # how fast to spin the event loop while waiting

JOINT_NAMES = [
    'FR_WHEEL', 'FL_WHEEL', 'RR_WHEEL', 'RL_WHEEL',
    'Front Shoulder', 'Rear Shoulder', 'Front Drum', 'Rear Drum',
]


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class SingleCommandTest(Node):
    """Sends one JointCommand, then watches /joint_states for completion."""

    def __init__(self, joint_id: int, step_frequency: int,
                 steps: int, timeout_s: float) -> None:
        super().__init__('test_single_command')

        self.joint_id       = joint_id
        self.step_frequency = step_frequency
        self.steps          = steps
        self.timeout_s      = timeout_s

        self._latest_positions: list[float | None] = [None] * 8

        # Publisher
        self._pub = self.create_publisher(JointCommands, TOPIC_COMMANDS, 10)

        # Subscriber
        self._sub = self.create_subscription(
            JointState, TOPIC_STATES, self._state_callback, 10)

        self.get_logger().info(
            f'SingleCommandTest | joint={joint_id} ({JOINT_NAMES[joint_id]}) | '
            f'freq={step_frequency:+d} Hz | steps={steps} | timeout={timeout_s}s'
        )

    # ------------------------------------------------------------------

    def _state_callback(self, msg: JointState) -> None:
        for i, pos in enumerate(msg.position):
            if i < 8:
                self._latest_positions[i] = pos

    def position(self) -> float | None:
        return self._latest_positions[self.joint_id]

    # ------------------------------------------------------------------

    def send_command(self) -> None:
        """Publish the single JointCommand."""
        cmd = JointCommand()
        cmd.joint_id       = self.joint_id
        cmd.step_frequency = self.step_frequency
        cmd.steps          = self.steps
        cmd.enable         = True

        msg = JointCommands()
        msg.commands.append(cmd)

        self._pub.publish(msg)
        self.get_logger().info(
            f'▶  Sent: joint={self.joint_id} freq={self.step_frequency:+d} steps={self.steps}'
        )

    def wait_for_completion(self) -> bool:
        """
        Block until the joint stops moving or timeout expires.
        Returns True if the joint reached rest, False on timeout.
        """
        poll = 1.0 / POLL_HZ
        deadline      = time.monotonic() + self.timeout_s
        still_since   = None
        prev_pos      = self.position()
        sample_count  = 0

        self.get_logger().info('⏳ Waiting for joint to complete motion …')

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=poll)
            cur_pos = self.position()

            if cur_pos is None or prev_pos is None:
                prev_pos = cur_pos
                continue

            moved = abs(cur_pos - prev_pos)
            prev_pos = cur_pos
            sample_count += 1

            if sample_count % int(POLL_HZ) == 0:          # log once per second
                self.get_logger().info(
                    f'   pos={cur_pos:.4f} rad  Δ={moved:.5f} rad'
                )

            if moved < STILL_THRESHOLD_RAD:
                if still_since is None:
                    still_since = time.monotonic()
                elif time.monotonic() - still_since >= STILL_DURATION_S:
                    return True
            else:
                still_since = None

        return False


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description='Publish a single JointCommand and wait for completion.')
    p.add_argument('--joint',   type=int,   default=0,    help='Joint index (default: 0)')
    p.add_argument('--freq',    type=int,   default=800,  help='Step frequency Hz (default: 800)')
    p.add_argument('--steps',   type=int,   default=2000, help='Number of steps (default: 2000)')
    p.add_argument('--timeout', type=float, default=30.0, help='Timeout in seconds (default: 30)')
    return p.parse_args()


def main(args=None) -> None:
    ns = parse_args()
    rclpy.init(args=args)
    node = SingleCommandTest(
        joint_id=ns.joint,
        step_frequency=ns.freq,
        steps=ns.steps,
        timeout_s=ns.timeout,
    )

    # Brief warm-up spin so the subscriber can receive at least one state message
    node.get_logger().info('Warming up (waiting for first /joint_states message)…')
    warmup_deadline = time.monotonic() + 5.0
    while node.position() is None and time.monotonic() < warmup_deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    start_pos = node.position()
    if start_pos is None:
        node.get_logger().warn(
            'No /joint_states received within 5 s. '
            'Is the firmware connected and the Micro-ROS agent running?'
        )

    t_send = time.monotonic()
    node.send_command()
    completed = node.wait_for_completion()
    elapsed = time.monotonic() - t_send

    end_pos = node.position()
    delta   = (end_pos - start_pos) if (end_pos is not None and start_pos is not None) else None

    if completed:
        node.get_logger().info(
            f'✅ Motion complete in {elapsed:.2f} s | '
            f'start={start_pos:.4f} rad  end={end_pos:.4f} rad  '
            f'Δ={delta:+.4f} rad'
        )
    else:
        node.get_logger().error(
            f'❌ Timeout after {elapsed:.2f} s — joint did not come to rest. '
            f'Last position: {end_pos:.4f} rad'
        )

    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if completed else 1)


if __name__ == '__main__':
    main()
