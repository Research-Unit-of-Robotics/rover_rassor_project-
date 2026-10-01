#!/usr/bin/env python3
"""
test_erratic_commands.py — Random erratic joystick-like commands.

Migrated from onboard_ws/src/rassor_kinematics/rassor_kinematics/joint_command_test_publisher.py
and updated to use rassor_interfaces/msg/JointCommands (array of JointCommand)
instead of the old flat JointCommand message.

Simulates a joystick operator sending irregular, bursty commands to all 8 joints.
Publishes at a guaranteed minimum of PUBLISH_RATE_HZ via a high-rate timer;
individual command values are regenerated at random intervals to mimic erratic
human input. Step frequencies are capped at MAX_STEP_FREQUENCY.

Joint slot mapping (mirrors MCU robot_joints[]):
  0  FR_WHEEL
  1  FL_WHEEL
  2  RR_WHEEL
  3  RL_WHEEL
  4  Front shoulder
  5  Rear  shoulder
  6  Front drum
  7  Rear  drum

Usage:
    # From the project root (after sourcing the workspace):
    python3 tests/test_erratic_commands.py

    # Override enabled joints via environment variable (comma-separated indices):
    ENABLED_JOINTS=0,1,2,3 python3 tests/test_erratic_commands.py
"""

import math
import os
import random

import rclpy
from rclpy.node import Node
from rassor_interfaces.msg import JointCommand, JointCommands

# ---------------------------------------------------------------------------
# Tuneable constants
# ---------------------------------------------------------------------------

# Hard cap on any single joint's |step_frequency| [Hz / steps-per-second].
MAX_STEP_FREQUENCY: int = 1300

# Step count range per command [steps].  Values are drawn from
# [STEPS_MIN, STEPS_MAX] and re-randomised together with the frequency.
STEPS_MIN: int = 200
STEPS_MAX: int = 5000

# Guaranteed minimum publish rate [Hz].
PUBLISH_RATE_HZ: float = 10.0

# How often (seconds) the "joystick" input is re-randomised.
# Values are drawn from [CHANGE_INTERVAL_MIN, CHANGE_INTERVAL_MAX].
CHANGE_INTERVAL_MIN: float = 0.5
CHANGE_INTERVAL_MAX: float = 2.0

# Number of joints as defined by the firmware.
NUM_JOINTS: int = 8

# Which joints are normally enabled in a driving scenario.
# Override via the ENABLED_JOINTS env-var: e.g. ENABLED_JOINTS=0,1,2,3
_env_joints = os.environ.get('ENABLED_JOINTS', '0,1,2,3')
ENABLED_JOINTS: list[int] = [int(x) for x in _env_joints.split(',') if x.strip().isdigit()]


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class ErraticCommandPublisher(Node):
    """
    Publishes erratic, joystick-like JointCommands messages at >= PUBLISH_RATE_HZ.

    Two independent timers are used:
      - ``_publish_timer`` fires at exactly PUBLISH_RATE_HZ and sends the
        current command snapshot, guaranteeing the minimum publish frequency.
      - ``_change_timer`` fires at a random interval and picks new random
        step-frequency values, simulating erratic joystick input.

    Each publish sends a JointCommands message whose ``commands`` array contains
    one JointCommand per *enabled* joint, addressing the firmware via joint_id.
    """

    def __init__(self) -> None:
        super().__init__('test_erratic_commands')

        # Current command state (shared between the two timers)
        self._step_frequency: list[int] = [0] * NUM_JOINTS
        self._steps:          list[int] = [STEPS_MIN] * NUM_JOINTS   # randomised each cycle
        self._enable: list[bool] = [(i in ENABLED_JOINTS) for i in range(NUM_JOINTS)]

        # Publisher — JointCommands (array)
        self._publisher = self.create_publisher(
            JointCommands,
            '/joint_commands',
            qos_profile=10,
        )

        # High-rate publish timer
        self._publish_timer = self.create_timer(
            1.0 / PUBLISH_RATE_HZ,
            self._publish_callback,
        )

        # Change timer — re-arms itself with a new random interval each time
        self._change_timer = self.create_timer(
            self._random_change_interval(),
            self._change_callback,
        )

        self.get_logger().info(
            f'ErraticCommandPublisher started | '
            f'publish_rate={PUBLISH_RATE_HZ} Hz | '
            f'max_step_frequency=±{MAX_STEP_FREQUENCY} | '
            f'steps=[{STEPS_MIN}, {STEPS_MAX}] | '
            f'enabled_joints={ENABLED_JOINTS}'
        )

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _random_change_interval() -> float:
        """Return a random interval in [CHANGE_INTERVAL_MIN, CHANGE_INTERVAL_MAX]."""
        return random.uniform(CHANGE_INTERVAL_MIN, CHANGE_INTERVAL_MAX)

    def _randomise_commands(self) -> None:
        """
        Generate a new erratic joystick snapshot.

        Uses a sine-perturbed random walk so consecutive values look
        like someone wiggling an analogue stick rather than pure white noise.
        Step counts are drawn uniformly from [STEPS_MIN, STEPS_MAX] each cycle.
        """
        t = self.get_clock().now().nanoseconds * 1e-9

        for i in range(NUM_JOINTS):
            if not self._enable[i]:
                self._step_frequency[i] = 0
                self._steps[i] = 0
                continue

            # Slow sinusoidal drift + random perturbation (joystick feel)
            phase_offset = i * (math.pi / 4.0)
            drift = math.sin(t * 0.8 + phase_offset)
            noise = random.uniform(-1.0, 1.0)
            raw   = (0.6 * drift + 0.4 * noise)

            freq = int(raw * MAX_STEP_FREQUENCY)
            freq = max(-MAX_STEP_FREQUENCY, min(MAX_STEP_FREQUENCY, freq))
            self._step_frequency[i] = freq

            # Random step count (always positive; direction is given by freq sign)
            self._steps[i] = random.randint(STEPS_MIN, STEPS_MAX)

        self.get_logger().debug(
            f'[joystick] new freq={self._step_frequency}  steps={self._steps}'
        )

    # ------------------------------------------------------------------
    # Timer callbacks
    # ------------------------------------------------------------------

    def _publish_callback(self) -> None:
        """Publish the current command snapshot as a JointCommands message."""
        msg = JointCommands()
        for i in range(NUM_JOINTS):
            cmd = JointCommand()
            cmd.joint_id       = i
            cmd.step_frequency = self._step_frequency[i]
            cmd.steps          = self._steps[i]   # random positive int, re-drawn each cycle
            cmd.enable         = self._enable[i]
            msg.commands.append(cmd)
        self._publisher.publish(msg)

    def _change_callback(self) -> None:
        """
        Pick new random step-frequency values and re-arm with a fresh interval.

        The timer is destroyed and recreated because ROS 2 timers do not
        support changing their period after creation.
        """
        self._randomise_commands()
        self.destroy_timer(self._change_timer)
        self._change_timer = self.create_timer(
            self._random_change_interval(),
            self._change_callback,
        )


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ErraticCommandPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down erratic command publisher.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
