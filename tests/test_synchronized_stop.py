#!/usr/bin/env python3
"""
test_synchronized_stop.py — Multiple joints at different speeds, same stop time.

Objective: Command several joints with different step counts and step frequencies
such that they all complete their motion profile at (approximately) the same
wall-clock time, then validate via /joint_states that the joints actually stop
within a configurable tolerance of each other.

How it works
------------
Given a desired total duration T and per-joint step counts:
  - peak_frequency[i] = steps[i] / T  (capped at MAX_STEP_FREQUENCY)
The joint with the most steps runs at MAX_STEP_FREQUENCY; the rest run at
proportionally lower frequencies.  Because the firmware uses an acceleration
profile, the wall-clock finish time will be slightly longer than T — the test
measures the *actual* stop times and checks they are within SYNC_TOLERANCE_S
of each other.

Configure the joints / steps in the JOINT_GOALS constant at the top of this file.

Usage:
    python3 tests/test_synchronized_stop.py

Edit JOINT_GOALS to change which joints and how many steps each should travel.
"""

from __future__ import annotations

import sys
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from rassor_interfaces.msg import JointCommand, JointCommands

# ---------------------------------------------------------------------------
# Configuration — edit these to set up the test
# ---------------------------------------------------------------------------

@dataclass
class JointGoal:
    joint_id:  int    # firmware joint index
    steps:     int    # total steps to travel
    direction: int    # +1 forward, -1 reverse

JOINT_GOALS: list[JointGoal] = [
    JointGoal(joint_id=0, steps=4000, direction=+1),   # FR_WHEEL — most steps
    JointGoal(joint_id=1, steps=2000, direction=+1),   # FL_WHEEL — half the steps
    JointGoal(joint_id=2, steps=3000, direction=+1),   # RR_WHEEL — 3/4 steps
    JointGoal(joint_id=3, steps=1000, direction=+1),   # RL_WHEEL — 1/4 steps
]

MAX_STEP_FREQUENCY: int = 1300   # firmware hard cap [Hz]

# How close the actual stop times must be to call the test a success [seconds]
SYNC_TOLERANCE_S: float = 0.5

# Polling and detection settings
POLL_HZ             = 50.0
STILL_THRESHOLD_RAD = 0.005
STILL_WINDOW_S      = 1.0   # must be below threshold for this long → declared stopped

TOPIC_COMMANDS = '/joint_commands'
TOPIC_STATES   = '/joint_states'

JOINT_NAMES = [
    'FR_WHEEL', 'FL_WHEEL', 'RR_WHEEL', 'RL_WHEEL',
    'Front Shoulder', 'Rear Shoulder', 'Front Drum', 'Rear Drum',
]


# ---------------------------------------------------------------------------
# Frequency calculation
# ---------------------------------------------------------------------------

def compute_frequencies(goals: list[JointGoal]) -> dict[int, int]:
    """
    Compute peak step frequency for each joint so they all finish at the same time.

    The joint with the most steps runs at MAX_STEP_FREQUENCY; all others are
    scaled proportionally.  The time T is implicitly steps_max / MAX_STEP_FREQUENCY.

    Returns {joint_id: step_frequency (signed)}.
    """
    max_steps = max(g.steps for g in goals)
    freqs: dict[int, int] = {}
    for g in goals:
        freq = int(MAX_STEP_FREQUENCY * g.steps / max_steps)
        freq = max(1, min(MAX_STEP_FREQUENCY, freq))   # clamp to [1, MAX]
        freqs[g.joint_id] = freq * g.direction
    return freqs


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

@dataclass
class JointTracker:
    joint_id:      int
    steps:         int
    assigned_freq: int
    stopped_at_s:  float | None       = None   # wall time when declared stopped
    still_since:   float | None       = None
    prev_pos:      float | None       = None
    pos_log:       list[tuple[float, float]] = field(default_factory=list)


class SynchronizedStopTest(Node):
    """
    Sends coordinated commands to multiple joints and monitors when each one stops.
    """

    def __init__(self, goals: list[JointGoal]) -> None:
        super().__init__('test_synchronized_stop')

        freqs = compute_frequencies(goals)
        self._trackers: dict[int, JointTracker] = {
            g.joint_id: JointTracker(
                joint_id=g.joint_id,
                steps=g.steps,
                assigned_freq=freqs[g.joint_id],
            )
            for g in goals
        }

        self._pub = self.create_publisher(JointCommands, TOPIC_COMMANDS, 10)
        self._sub = self.create_subscription(
            JointState, TOPIC_STATES, self._state_cb, 10)

        self.get_logger().info('SynchronizedStopTest initialised:')
        for g in goals:
            f = freqs[g.joint_id]
            est_T = g.steps / abs(f)
            self.get_logger().info(
                f'  joint={g.joint_id} ({JOINT_NAMES[g.joint_id]}) '
                f'steps={g.steps}  freq={f:+d} Hz  est_T≈{est_T:.2f}s'
            )

    # ------------------------------------------------------------------

    def _state_cb(self, msg: JointState) -> None:
        now = time.monotonic()
        for jid, tracker in self._trackers.items():
            if tracker.stopped_at_s is not None:
                continue                         # already declared stopped
            if jid >= len(msg.position):
                continue

            pos = msg.position[jid]
            tracker.pos_log.append((now, pos))

            if tracker.prev_pos is None:
                tracker.prev_pos = pos
                return

            moved = abs(pos - tracker.prev_pos)
            tracker.prev_pos = pos

            if moved < STILL_THRESHOLD_RAD:
                if tracker.still_since is None:
                    tracker.still_since = now
                elif now - tracker.still_since >= STILL_WINDOW_S:
                    tracker.stopped_at_s = tracker.still_since + STILL_WINDOW_S
                    self.get_logger().info(
                        f'🛑 Joint {jid} ({JOINT_NAMES[jid]}) stopped at '
                        f't={tracker.stopped_at_s - self._t_send:.3f}s'
                    )
            else:
                tracker.still_since = None

    # ------------------------------------------------------------------

    def _all_stopped(self) -> bool:
        return all(t.stopped_at_s is not None for t in self._trackers.values())

    def run(self, timeout_s: float = 60.0) -> bool:
        poll = 1.0 / POLL_HZ

        # Warm up
        self.get_logger().info('Warming up…')
        wd = time.monotonic() + 5.0
        any_pos_received = False
        while not any_pos_received and time.monotonic() < wd:
            rclpy.spin_once(self, timeout_sec=0.1)
            any_pos_received = any(
                t.prev_pos is not None for t in self._trackers.values()
            )

        # Send all commands in a single JointCommands message
        msg = JointCommands()
        for tracker in self._trackers.values():
            cmd = JointCommand()
            cmd.joint_id       = tracker.joint_id
            cmd.step_frequency = tracker.assigned_freq
            cmd.steps          = tracker.steps
            cmd.enable         = True
            msg.commands.append(cmd)

        self._t_send = time.monotonic()
        self._pub.publish(msg)
        self.get_logger().info(
            f'▶  Commands sent ({len(msg.commands)} joints) — waiting for all to stop…'
        )

        deadline = self._t_send + timeout_s
        while not self._all_stopped() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=poll)

        # ── Analysis ──────────────────────────────────────────────────
        stop_times = {
            jid: t.stopped_at_s - self._t_send
            for jid, t in self._trackers.items()
            if t.stopped_at_s is not None
        }
        missing = [jid for jid, t in self._trackers.items() if t.stopped_at_s is None]

        if missing:
            self.get_logger().error(
                f'❌ Timeout — joints {missing} never stopped within {timeout_s}s'
            )
            return False

        earliest = min(stop_times.values())
        latest   = max(stop_times.values())
        spread   = latest - earliest

        self.get_logger().info('--- Stop times ---')
        for jid, st in stop_times.items():
            self.get_logger().info(
                f'  joint={jid} ({JOINT_NAMES[jid]})  t_stop={st:.3f}s'
            )

        if spread <= SYNC_TOLERANCE_S:
            self.get_logger().info(
                f'✅ PASS — all joints stopped within {spread:.3f}s of each other '
                f'(tolerance={SYNC_TOLERANCE_S}s)'
            )
            return True
        else:
            self.get_logger().error(
                f'❌ FAIL — stop-time spread={spread:.3f}s exceeds '
                f'tolerance={SYNC_TOLERANCE_S}s '
                f'(earliest={earliest:.3f}s, latest={latest:.3f}s)'
            )
            return False


# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = SynchronizedStopTest(JOINT_GOALS)
    ok   = node.run(timeout_s=60.0)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
