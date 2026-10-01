#!/usr/bin/env python3
"""
test_encoder_validation.py — Validate command execution against encoder reads.

Sends a step command to a joint and compares the expected angular displacement
(derived from the commanded steps) against the actual displacement measured by
the encoder via /joint_states.

Expected displacement formula:
    θ_expected = (steps / steps_per_rev) * 2π / gear_ratio  [radians]

    Where:
      steps_per_rev  — full steps per motor revolution (default: 200)
      gear_ratio     — planetary gearbox ratio (default: 16.0)
                       NOTE: gear_ratio divides because the encoder sits on
                       the OUTPUT shaft, so N motor revs → 1 output rev.

If the firmware encoder returns radians at the MOTOR shaft, set --gear-ratio 1.0.
Adjust the formula below to match your encoder placement.

Usage:
    python3 tests/test_encoder_validation.py [OPTIONS]

Options:
    --joint         <int>   Joint index (default: 0 = FR_WHEEL)
    --freq          <int>   Step frequency in Hz (default: 600)
    --steps         <int>   Number of steps to command (default: 1000)
    --steps-per-rev <int>   Full steps per motor revolution (default: 200)
    --gear-ratio    <float> Planetary gearbox ratio (default: 16.0)
    --tolerance     <float> Acceptable error fraction, e.g. 0.05 = 5% (default: 0.10)
    --timeout       <float> Max seconds to wait for completion (default: 30)

Example:
    python3 tests/test_encoder_validation.py --joint 0 --freq 600 --steps 1000
"""

from __future__ import annotations

import argparse
import math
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
POLL_HZ             = 50.0

JOINT_NAMES = [
    'FR_WHEEL', 'FL_WHEEL', 'RR_WHEEL', 'RL_WHEEL',
    'Front Shoulder', 'Rear Shoulder', 'Front Drum', 'Rear Drum',
]


# ---------------------------------------------------------------------------

class EncoderValidationTest(Node):
    """
    Publishes a step command, waits for the joint to stop, then checks whether
    the actual angular displacement from the encoder matches the expected value.
    """

    def __init__(self, joint_id: int, step_frequency: int, steps: int,
                 steps_per_rev: int, gear_ratio: float,
                 tolerance: float, timeout_s: float) -> None:
        super().__init__('test_encoder_validation')

        self.joint_id       = joint_id
        self.step_frequency = step_frequency
        self.steps          = steps
        self.steps_per_rev  = steps_per_rev
        self.gear_ratio     = gear_ratio
        self.tolerance      = tolerance
        self.timeout_s      = timeout_s

        # Encoder position tracking
        self._positions: list[float | None] = [None] * 8
        self._pos_log:   list[tuple[float, float]] = []   # (wall_time, pos)

        self._pub = self.create_publisher(JointCommands, TOPIC_COMMANDS, 10)
        self._sub = self.create_subscription(
            JointState, TOPIC_STATES, self._state_cb, 10)

        # Compute expected displacement
        # θ = (steps / steps_per_rev) * 2π * (1 / gear_ratio)
        # The gear_ratio divides because it takes gear_ratio motor revolutions
        # to produce 1 output-shaft revolution.
        self._expected_rad = (steps / steps_per_rev) * 2.0 * math.pi / gear_ratio

        self.get_logger().info(
            f'EncoderValidationTest | joint={joint_id} ({JOINT_NAMES[joint_id]}) | '
            f'freq={step_frequency:+d} Hz | steps={steps} | '
            f'expected displacement={self._expected_rad:.4f} rad '
            f'({math.degrees(self._expected_rad):.2f}°) | '
            f'tolerance={tolerance*100:.1f}%'
        )

    # ------------------------------------------------------------------

    def _state_cb(self, msg: JointState) -> None:
        now = time.monotonic()
        for i, pos in enumerate(msg.position):
            if i < 8:
                self._positions[i] = pos
        if self.joint_id < len(msg.position):
            self._pos_log.append((now, msg.position[self.joint_id]))

    def _position(self) -> float | None:
        return self._positions[self.joint_id]

    # ------------------------------------------------------------------

    def _wait_for_rest(self) -> bool:
        """Block until the joint stops or timeout expires. Returns True on rest."""
        poll     = 1.0 / POLL_HZ
        deadline = time.monotonic() + self.timeout_s
        still_since = None
        prev_pos    = self._position()

        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=poll)
            cur_pos = self._position()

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
        # Warm up — wait for first encoder reading
        self.get_logger().info('Waiting for first /joint_states message…')
        wd = time.monotonic() + 5.0
        while self._position() is None and time.monotonic() < wd:
            rclpy.spin_once(self, timeout_sec=0.1)

        pos_before = self._position()
        if pos_before is None:
            self.get_logger().error(
                '❌ No encoder data received within 5s. '
                'Is the firmware connected and the Micro-ROS agent running?'
            )
            return False

        self.get_logger().info(f'📍 Starting position: {pos_before:.4f} rad')
        self._pos_log.clear()

        # Send the command
        cmd = JointCommand()
        cmd.joint_id       = self.joint_id
        cmd.step_frequency = self.step_frequency
        cmd.steps          = self.steps
        cmd.enable         = True

        msg = JointCommands()
        msg.commands.append(cmd)

        t_send = time.monotonic()
        self._pub.publish(msg)
        self.get_logger().info(
            f'▶  Command sent: freq={self.step_frequency:+d} Hz, steps={self.steps}'
        )

        # Wait for motion to complete
        rested = self._wait_for_rest()
        elapsed = time.monotonic() - t_send

        pos_after = self._position()

        # ── Analysis ──────────────────────────────────────────────────
        if pos_after is None or pos_before is None:
            self.get_logger().error('❌ Could not read encoder positions.')
            return False

        actual_displacement   = pos_after - pos_before
        expected_displacement = self._expected_rad * (1 if self.step_frequency >= 0 else -1)

        if abs(expected_displacement) < 1e-6:
            self.get_logger().warn('Expected displacement is ~0; skipping ratio check.')
            return rested

        error_fraction = abs(actual_displacement - expected_displacement) / abs(expected_displacement)
        passed = rested and error_fraction <= self.tolerance

        self.get_logger().info('─' * 60)
        self.get_logger().info(f'  Joint:               {self.joint_id} ({JOINT_NAMES[self.joint_id]})')
        self.get_logger().info(f'  Steps commanded:     {self.steps}')
        self.get_logger().info(f'  Step frequency:      {self.step_frequency:+d} Hz')
        self.get_logger().info(f'  Steps/rev:           {self.steps_per_rev}')
        self.get_logger().info(f'  Gear ratio:          {self.gear_ratio}:1')
        self.get_logger().info(f'  Motion time:         {elapsed:.2f}s')
        self.get_logger().info(f'  Position BEFORE:     {pos_before:+.4f} rad  ({math.degrees(pos_before):+.2f}°)')
        self.get_logger().info(f'  Position AFTER:      {pos_after:+.4f} rad  ({math.degrees(pos_after):+.2f}°)')
        self.get_logger().info(f'  Actual displacement: {actual_displacement:+.4f} rad  ({math.degrees(actual_displacement):+.2f}°)')
        self.get_logger().info(f'  Expected displ.:     {expected_displacement:+.4f} rad  ({math.degrees(expected_displacement):+.2f}°)')
        self.get_logger().info(f'  Error:               {error_fraction*100:.2f}%  (tolerance={self.tolerance*100:.1f}%)')
        self.get_logger().info('─' * 60)

        if not rested:
            self.get_logger().error('❌ TIMEOUT — joint never came to rest.')
        elif passed:
            self.get_logger().info('✅ PASS — encoder displacement matches commanded steps.')
        else:
            self.get_logger().error(
                f'❌ FAIL — displacement error {error_fraction*100:.2f}% '
                f'exceeds tolerance {self.tolerance*100:.1f}%.'
            )

        # Print position log
        self.get_logger().info(f'--- Position log ({len(self._pos_log)} samples) ---')
        for t_s, pos in self._pos_log:
            print(f'  t={t_s - t_send:7.3f}s  pos={pos:+.5f} rad  ({math.degrees(pos):+.2f}°)')

        return passed


# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description='Validate joint command execution against encoder readings.')
    p.add_argument('--joint',         type=int,   default=0,    help='Joint index (default: 0)')
    p.add_argument('--freq',          type=int,   default=600,  help='Step frequency Hz (default: 600)')
    p.add_argument('--steps',         type=int,   default=1000, help='Steps to command (default: 1000)')
    p.add_argument('--steps-per-rev', type=int,   default=200,  help='Steps per motor revolution (default: 200)')
    p.add_argument('--gear-ratio',    type=float, default=16.0, help='Gearbox ratio (default: 16.0)')
    p.add_argument('--tolerance',     type=float, default=0.10, help='Error tolerance fraction (default: 0.10 = 10%%)')
    p.add_argument('--timeout',       type=float, default=30.0, help='Completion timeout seconds (default: 30)')
    return p.parse_args()


def main(args=None) -> None:
    ns = parse_args()
    rclpy.init(args=args)
    node = EncoderValidationTest(
        joint_id      = ns.joint,
        step_frequency= ns.freq,
        steps         = ns.steps,
        steps_per_rev = ns.steps_per_rev,
        gear_ratio    = ns.gear_ratio,
        tolerance     = ns.tolerance,
        timeout_s     = ns.timeout,
    )
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
