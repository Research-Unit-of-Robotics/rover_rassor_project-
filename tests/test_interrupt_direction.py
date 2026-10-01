#!/usr/bin/env python3
"""
test_interrupt_direction.py — Test direction interrupt and firmware deceleration.

Sends a high-frequency forward command (e.g. +1300 Hz, 5000 steps) and then,
after a short configurable delay, immediately sends the opposite-direction
command (e.g. -1300 Hz, 5000 steps).

The test records the joint position throughout execution so you can inspect
the /joint_states log to confirm the firmware smoothly decelerates before
changing direction (the motion profile should show a velocity ramp-down, not
a hard stop).

Usage:
    python3 tests/test_interrupt_direction.py [OPTIONS]

Options:
    --joint <int>    Joint index to command (default: 0 = FR_WHEEL)
    --freq  <int>    Initial forward step frequency in Hz (default: 1300)
    --steps <int>    Steps for BOTH commands (default: 5000)
    --delay <float>  Seconds after first command before sending the opposite (default: 0.3)
    --timeout <float> Max seconds to wait after second command for joint to stop (default: 30)

Example:
    python3 tests/test_interrupt_direction.py --joint 0 --freq 1300 --steps 5000 --delay 0.3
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
TOPIC_COMMANDS = '/joint_commands'
TOPIC_STATES   = '/joint_states'

STILL_THRESHOLD_RAD = 0.005
STILL_DURATION_S    = 1.5
POLL_HZ             = 50.0   # higher rate to capture the velocity profile clearly

JOINT_NAMES = [
    'FR_WHEEL', 'FL_WHEEL', 'RR_WHEEL', 'RL_WHEEL',
    'Front Shoulder', 'Rear Shoulder', 'Front Drum', 'Rear Drum',
]


# ---------------------------------------------------------------------------

class DirectionInterruptTest(Node):
    """
    Sends a forward command, waits `delay_s`, then sends the reverse command.
    Records position samples throughout so the deceleration profile can be
    inspected.
    """

    def __init__(self, joint_id: int, freq: int, steps: int,
                 delay_s: float, timeout_s: float) -> None:
        super().__init__('test_interrupt_direction')

        self.joint_id  = joint_id
        self.freq      = freq           # positive = forward
        self.steps     = steps
        self.delay_s   = delay_s
        self.timeout_s = timeout_s

        self._latest_pos: float | None = None
        # Timestamped position log: list of (wall_time_s, position_rad)
        self._pos_log: list[tuple[float, float]] = []

        self._pub = self.create_publisher(JointCommands, TOPIC_COMMANDS, 10)
        self._sub = self.create_subscription(
            JointState, TOPIC_STATES, self._state_cb, 10)

        self.get_logger().info(
            f'DirectionInterruptTest | joint={joint_id} ({JOINT_NAMES[joint_id]}) | '
            f'forward={freq:+d} Hz / {steps} steps | '
            f'interrupt after {delay_s:.2f}s | reverse={-freq:+d} Hz'
        )

    # ------------------------------------------------------------------

    def _state_cb(self, msg: JointState) -> None:
        if self.joint_id < len(msg.position):
            pos = msg.position[self.joint_id]
            self._latest_pos = pos
            self._pos_log.append((time.monotonic(), pos))

    def _send(self, step_frequency: int, steps: int) -> None:
        cmd = JointCommand()
        cmd.joint_id       = self.joint_id
        cmd.step_frequency = step_frequency
        cmd.steps          = steps
        cmd.enable         = True

        msg = JointCommands()
        msg.commands.append(cmd)
        self._pub.publish(msg)

    def _wait_still(self) -> bool:
        """Spin until the joint is stationary or timeout expires. Returns True on rest."""
        poll     = 1.0 / POLL_HZ
        deadline = time.monotonic() + self.timeout_s
        still_since = None
        prev_pos    = self._latest_pos

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=poll)
            cur_pos = self._latest_pos

            if cur_pos is None or prev_pos is None:
                prev_pos = cur_pos
                continue

            moved    = abs(cur_pos - prev_pos)
            prev_pos = cur_pos

            if moved < STILL_THRESHOLD_RAD:
                if still_since is None:
                    still_since = time.monotonic()
                elif time.monotonic() - still_since >= STILL_DURATION_S:
                    return True
            else:
                still_since = None

        return False

    # ------------------------------------------------------------------

    def run(self) -> bool:
        poll = 1.0 / POLL_HZ

        # Warm up
        self.get_logger().info('Warming up…')
        wd = time.monotonic() + 5.0
        while self._latest_pos is None and time.monotonic() < wd:
            rclpy.spin_once(self, timeout_sec=0.1)

        pos_before = self._latest_pos
        t0 = time.monotonic()

        # ── Phase 1: forward command ──────────────────────────────────
        self.get_logger().info(
            f'▶  Phase 1 — FORWARD: freq={self.freq:+d} Hz, steps={self.steps}'
        )
        self._send(self.freq, self.steps)

        phase1_deadline = t0 + self.delay_s
        while time.monotonic() < phase1_deadline:
            rclpy.spin_once(self, timeout_sec=poll)

        t_interrupt = time.monotonic() - t0

        # ── Phase 2: interrupt with reverse command ───────────────────
        self.get_logger().info(
            f'↩  Phase 2 — REVERSE interrupt at t={t_interrupt:.3f}s: '
            f'freq={-self.freq:+d} Hz, steps={self.steps}'
        )
        self._send(-self.freq, self.steps)

        completed = self._wait_still()
        t_total   = time.monotonic() - t0
        pos_after = self._latest_pos

        # ── Report ────────────────────────────────────────────────────
        delta = ((pos_after - pos_before)
                 if pos_after is not None and pos_before is not None else None)

        if completed:
            self.get_logger().info(
                f'✅ Motion complete in {t_total:.2f}s | '
                f'net displacement: {delta:+.4f} rad'
            )
        else:
            self.get_logger().error(
                f'❌ Timeout — joint did not come to rest within {self.timeout_s}s'
            )

        # Print position log for post-analysis
        self.get_logger().info(
            f'--- Position log ({len(self._pos_log)} samples) ---'
        )
        for t_s, pos in self._pos_log:
            rel_t = t_s - t0
            print(f'  t={rel_t:7.3f}s  pos={pos:+.5f} rad')

        return completed


# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description='Direction interrupt / deceleration test.')
    p.add_argument('--joint',   type=int,   default=0,    help='Joint index (default: 0)')
    p.add_argument('--freq',    type=int,   default=1300, help='Forward step frequency Hz (default: 1300)')
    p.add_argument('--steps',   type=int,   default=5000, help='Steps for both commands (default: 5000)')
    p.add_argument('--delay',   type=float, default=0.3,  help='Seconds before interrupt (default: 0.3)')
    p.add_argument('--timeout', type=float, default=30.0, help='Max wait after interrupt (default: 30)')
    return p.parse_args()


def main(args=None) -> None:
    ns = parse_args()
    rclpy.init(args=args)
    node = DirectionInterruptTest(
        joint_id=ns.joint,
        freq=ns.freq,
        steps=ns.steps,
        delay_s=ns.delay,
        timeout_s=ns.timeout,
    )
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
