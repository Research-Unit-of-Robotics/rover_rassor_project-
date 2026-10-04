#!/usr/bin/env python3
"""
rassor_kinematics_node — RASSOR joint kinematics bridge.

Subscribes to a TwistStamped velocity command and publishes a
common_msgs/msg/JointCommands (an array of common_msgs/msg/JointCommand)
to the Micro-ROS agent.

Each JointCommand in the array carries:
  • joint_id       — index in the MCU's robot_joints[] array
  • step_frequency — signed Hz target (sign = direction)
  • steps          — number of steps to execute before stopping
  • enable         — true = drive, false = lock/disable

The ``steps`` field is sized so the motor stays at cruise speed until the
next command arrives.  At 100 Hz the command period is 10 ms; the default
``steps_per_command`` of 100 provides ~77 ms of coasting headroom at max
frequency (see rassor_kinematics.yaml for the full sizing rationale).

Joint slot mapping (mirrors MCU firmware robot_joints[] index):
  0  Front-Right wheel
  1  Front-Left  wheel
  2  Rear-Right  wheel
  3  Rear-Left   wheel
  4  Front shoulder   (TODO)
  5  Rear  shoulder   (TODO)
  6  Front drum       (TODO)
  7  Rear  drum       (TODO)

Energy-saving behaviour:
  Wheel joints (0-3) are enabled only while motion commands arrive.
  After ``idle_timeout_s`` seconds of silence the wheels are disabled
  (enable = False, step_frequency = 0) to reduce stepper driver heat.
  Non-wheel joints stay disabled until their control loops are added.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from rassor_interfaces.msg import JointCommand, JointCommands

# ---------------------------------------------------------------------------
# Joint index constants — keep in sync with MCU firmware robot_joints[]
# ---------------------------------------------------------------------------
IDX_FR_WHEEL = 0
IDX_FL_WHEEL = 1
IDX_RR_WHEEL = 2
IDX_RL_WHEEL = 3
IDX_FRONT_SHOULDER = 4   # TODO: shoulder kinematics
IDX_REAR_SHOULDER = 5    # TODO: shoulder kinematics
IDX_FRONT_DRUM = 6       # TODO: drum control
IDX_REAR_DRUM = 7        # TODO: drum control

WHEEL_INDICES = [IDX_FL_WHEEL, IDX_RL_WHEEL, IDX_FR_WHEEL, IDX_RR_WHEEL]
NUM_JOINTS = 8


class RassorKinematics(Node):
    """Translates high-level velocity commands into per-joint step-frequency commands."""

    def __init__(self):
        super().__init__('rassor_kinematics_node')

        # ------------------------------------------------------------------
        # Parameters  (all defaults mirrored in rassor_bringup/config/rassor_kinematics.yaml)
        # ------------------------------------------------------------------
        self.declare_parameter('wheel_radius', 0.15)           # metres
        self.declare_parameter('track_width', 0.4545)          # metres, left↔right
        self.declare_parameter('steps_per_rev', 200)           # full steps / revolution
        self.declare_parameter('idle_timeout_s', 0.5)          # seconds before wheel disable
        self.declare_parameter('max_step_frequency', 1300.0)   # max steps/sec
        self.declare_parameter('gear_ratio', 16.0)             # 16:1 planetary gearbox
        self.declare_parameter('max_linear_vel', 0.5)          # m/s
        self.declare_parameter('max_angular_vel', 1.0)         # rad/s
        # Steps per command — how many steps the MCU executes before stopping
        # if no new command arrives.  Must be large enough to coast through one
        # full command period (10 ms at 100 Hz).  See YAML for sizing notes.
        self.declare_parameter('steps_per_command', 100)

        self._wheel_radius = self.get_parameter('wheel_radius').value
        self._track_width = self.get_parameter('track_width').value
        self._steps_per_rev = self.get_parameter('steps_per_rev').value
        self._idle_timeout_s = self.get_parameter('idle_timeout_s').value
        self._max_step_frequency = self.get_parameter('max_step_frequency').value
        self._gear_ratio = self.get_parameter('gear_ratio').value
        self._max_linear_vel = self.get_parameter('max_linear_vel').value
        self._max_angular_vel = self.get_parameter('max_angular_vel').value
        self._steps_per_command = self.get_parameter('steps_per_command').value

        # Precompute: steps_per_rev * gear_ratio / (2π * radius)  [steps / metre]
        self._steps_per_metre = (
            self._steps_per_rev * self._gear_ratio
            / (2.0 * math.pi * self._wheel_radius)
        )

        # ------------------------------------------------------------------
        # Internal state
        # ------------------------------------------------------------------
        # Current enable mask; all joints start disabled.
        self._enable: list[bool] = [False] * NUM_JOINTS

        # ------------------------------------------------------------------
        # Publisher
        # ------------------------------------------------------------------
        self._publisher = self.create_publisher(
            JointCommands,
            'joint_commands',
            10,
        )

        # ------------------------------------------------------------------
        # Subscriber
        # ------------------------------------------------------------------
        self._subscription = self.create_subscription(
            TwistStamped,
            'cmd_vel',
            self._cmd_vel_callback,
            10,
        )

        # ------------------------------------------------------------------
        # Idle timer — reset on every incoming command
        # ------------------------------------------------------------------
        self._idle_timer = self.create_timer(
            self._idle_timeout_s,
            self._idle_callback,
        )
        # Cancel immediately; will be re-armed on first message.
        self._idle_timer.cancel()

        self.get_logger().info(
            f'RassorKinematics node started '
            f'(wheel_radius={self._wheel_radius} m, '
            f'track_width={self._track_width} m, '
            f'steps_per_command={self._steps_per_command}, '
            f'idle_timeout={self._idle_timeout_s} s).'
        )

        achievable = self._max_step_frequency / self._steps_per_metre
        if achievable < self._max_linear_vel:
            self.get_logger().warn(
                f'max_linear_velocity ({self._max_linear_vel:.3f} m/s) exceeds '
                f'what max_step_frequency allows ({achievable:.3f} m/s). '
                f'Full-stick commands will be clamped.'
            )

    # ------------------------------------------------------------------
    # Private helpers
    # ------------------------------------------------------------------

    def _make_joint_command(
        self,
        joint_id: int,
        step_frequency: int,
        steps: int,
        enable: bool,
    ) -> JointCommand:
        """Construct a single JointCommand message."""
        cmd = JointCommand()
        cmd.joint_id = joint_id
        cmd.step_frequency = step_frequency
        cmd.steps = steps
        cmd.enable = enable
        return cmd

    # ------------------------------------------------------------------
    # Public helpers — reusable for future joint control subscribers
    # ------------------------------------------------------------------

    def set_joint_enable(self, indices: list[int], enabled: bool) -> None:
        """
        Enable or disable a set of joints and publish a JointCommands message.

        This is the single point of authority for modifying the enable mask.
        Future subscribers (e.g. for shoulder or drum control) should call
        this method rather than publishing independently.

        Args:
            indices: Joint indices to modify (see IDX_* constants above).
            enabled: True to drive the joint, False to lock / disable it.
        """
        for idx in indices:
            self._enable[idx] = enabled

        commands_msg = JointCommands()
        commands_msg.commands = [
            self._make_joint_command(idx, 0, 0, self._enable[idx])
            for idx in indices
        ]
        self._publisher.publish(commands_msg)
        self.get_logger().debug(
            f'set_joint_enable({indices}, {enabled}) → enable={self._enable}'
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _cmd_vel_callback(self, msg: TwistStamped) -> None:
        """Compute wheel step frequencies and publish a JointCommands message."""
        v_x = msg.twist.linear.x * self._max_linear_vel
        omega_z = msg.twist.angular.z * self._max_angular_vel

        # Differential-drive kinematics
        half_track = self._track_width / 2.0
        v_left = v_x - (omega_z * half_track)
        v_right = v_x + (omega_z * half_track)

        left_freq = round(v_left * self._steps_per_metre)
        right_freq = round(v_right * self._steps_per_metre)

        # Clamp to max step frequency while preserving direction
        peak = max(abs(left_freq), abs(right_freq))
        if peak > self._max_step_frequency:
            scale = self._max_step_frequency / peak
            left_freq = round(left_freq * scale)
            right_freq = round(right_freq * scale)

        # Enable all wheel joints
        for idx in WHEEL_INDICES:
            self._enable[idx] = True

        # Build sparse JointCommands array — only the four wheel joints
        commands_msg = JointCommands()
        commands_msg.commands = [
            self._make_joint_command(
                IDX_FL_WHEEL, left_freq,  self._steps_per_command, self._enable[IDX_FL_WHEEL]
            ),
            self._make_joint_command(
                IDX_RL_WHEEL, left_freq,  self._steps_per_command, self._enable[IDX_RL_WHEEL]
            ),
            self._make_joint_command(
                IDX_FR_WHEEL, right_freq, self._steps_per_command, self._enable[IDX_FR_WHEEL]
            ),
            self._make_joint_command(
                IDX_RR_WHEEL, right_freq, self._steps_per_command, self._enable[IDX_RR_WHEEL]
            ),
            # TODO: add shoulder commands (indices 4-5)
            # TODO: add drum commands    (indices 6-7)
        ]
        self._publisher.publish(commands_msg)

        # Re-arm the idle timer
        self._idle_timer.reset()

    def _idle_callback(self) -> None:
        """
        Called when no cmd_vel has been received for ``idle_timeout_s`` seconds.
        Disables wheel drivers to save energy.
        """
        self.get_logger().info('Idle timeout — disabling wheel drivers to save energy.')

        for idx in WHEEL_INDICES:
            self._enable[idx] = False

        # Publish zero-frequency disable commands for all four wheels
        commands_msg = JointCommands()
        commands_msg.commands = [
            self._make_joint_command(idx, 0, 0, False)
            for idx in WHEEL_INDICES
        ]
        self._publisher.publish(commands_msg)

        # Cancel timer until the next command arrives
        self._idle_timer.cancel()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = RassorKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
