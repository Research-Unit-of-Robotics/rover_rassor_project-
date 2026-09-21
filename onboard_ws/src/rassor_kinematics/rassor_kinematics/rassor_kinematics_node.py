#!/usr/bin/env python3
"""
rassor_kinematics_node — RASSOR joint kinematics bridge.

Subscribes to a TwistStamped velocity command and publishes a
rassor_interfaces/JointCommand to the Micro-ROS agent.

Joint slot mapping (mirrors MCU robot_joints[] index):
  0  Front-Left  wheel
  1  Rear-Left   wheel
  2  Front-Right wheel
  3  Rear-Right  wheel
  4  Front shoulder   (TODO)
  5  Rear  shoulder   (TODO)
  6  Front drum       (TODO)
  7  Rear  drum       (TODO)

Energy-saving behaviour:
  Wheel enable bits (0-3) are set to True only while motion commands arrive.
  After ``idle_timeout_s`` seconds of silence the wheels are disabled
  (enable = False, step_frequency = 0) to reduce stepper driver heat.
  Non-wheel joints are always disabled until their control loops are implemented.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from rassor_interfaces.msg import JointCommand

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
        # Parameters
        # ------------------------------------------------------------------
        self.declare_parameter('wheel_radius', 0.15)          # metres
        self.declare_parameter('track_width', 0.4545)         # metres, left↔right
        self.declare_parameter('steps_per_rev', 200)          # full steps / revolution
        self.declare_parameter('idle_timeout_s', 0.5)         # seconds before wheel disable
        self.declare_parameter('max_step_frequency', 1300.0)  # max steps/sec
        self.declare_parameter('gear_ratio', 16.0)            # 16:1 planetary gearbox
        self.declare_parameter('max_linear_vel', 0.5)         # m/s
        self.declare_parameter('max_angular_vel', 1.0)        # rad/s

        self._wheel_radius = self.get_parameter('wheel_radius').value
        self._track_width = self.get_parameter('track_width').value
        self._steps_per_rev = self.get_parameter('steps_per_rev').value
        self._idle_timeout_s = self.get_parameter('idle_timeout_s').value
        self._max_step_frequency = self.get_parameter('max_step_frequency').value
        self._gear_ratio = self.get_parameter('gear_ratio').value
        self._max_linear_vel = self.get_parameter('max_linear_vel').value
        self._max_angular_vel = self.get_parameter('max_angular_vel').value

        # Precompute: (steps_per_rev) / (2π × radius)  [steps / metre]
        self._steps_per_metre = self._steps_per_rev * self._gear_ratio / (2.0 * math.pi * self._wheel_radius)

        # ------------------------------------------------------------------
        # Internal state
        # ------------------------------------------------------------------
        # Current enable mask; all joints start disabled.
        self._enable: list[bool] = [False] * NUM_JOINTS

        # ------------------------------------------------------------------
        # Publisher
        # ------------------------------------------------------------------
        self._publisher = self.create_publisher(
            JointCommand,
            'joint_commands',  # Changed from 'rover_rassor/joint_commands'
            10,
        )

        # ------------------------------------------------------------------
        # Subscriber
        # ------------------------------------------------------------------
        self._subscription = self.create_subscription(
            TwistStamped,
            'cmd_vel',  # Changed from '/rover_rassor_controller/cmd_vel'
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
    # Public helpers — reusable for future joint control subscribers
    # ------------------------------------------------------------------

    def set_joint_enable(self, indices: list[int], enabled: bool) -> None:
        """
        Enable or disable a set of joints and publish a JointCommand.

        This is the single point of authority for modifying the enable mask.
        Future subscribers (e.g. for shoulder or drum control) should call
        this method rather than publishing independently.

        Args:
            indices: Joint indices to modify (see IDX_* constants above).
            enabled: True to drive the joint, False to lock / disable it.
        """
        for idx in indices:
            self._enable[idx] = enabled

        msg = JointCommand()
        msg.step_frequency = [0] * NUM_JOINTS  # frequencies are managed separately
        msg.enable = list(self._enable)
        self._publisher.publish(msg)
        self.get_logger().debug(
            f'set_joint_enable({indices}, {enabled}) → enable={self._enable}'
        )

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    def _cmd_vel_callback(self, msg: TwistStamped) -> None:
        """Compute wheel step frequencies and publish a full JointCommand."""
        v_x = msg.twist.linear.x * self._max_linear_vel
        omega_z = msg.twist.angular.z * self._max_angular_vel

        # Differential-drive kinematics
        half_track = self._track_width / 2.0
        v_left = v_x - (omega_z * half_track)
        v_right = v_x + (omega_z * half_track)

        left_steps = round(v_left * self._steps_per_metre)
        right_steps = round(v_right * self._steps_per_metre)

        peak = max(abs(left_steps), abs(right_steps))
        if peak > self._max_step_frequency:
            scale = self._max_step_frequency / peak
            left_steps *= scale
            right_steps *= scale

        # Build JointCommand
        joint_msg = JointCommand()
        joint_msg.step_frequency = [0] * NUM_JOINTS
        joint_msg.step_frequency[IDX_FL_WHEEL] = int(left_steps)
        joint_msg.step_frequency[IDX_RL_WHEEL] = int(left_steps)
        joint_msg.step_frequency[IDX_FR_WHEEL] = int(right_steps)
        joint_msg.step_frequency[IDX_RR_WHEEL] = int(right_steps)
        # TODO: compute shoulder step frequencies (indices 4-5)
        # TODO: compute drum step frequencies    (indices 6-7)

        # Enable wheels; keep non-wheel joints disabled until implemented
        for idx in WHEEL_INDICES:
            self._enable[idx] = True
        joint_msg.enable = list(self._enable)

        self._publisher.publish(joint_msg)

        # Re-arm the idle timer
        self._idle_timer.reset()

    def _idle_callback(self) -> None:
        """
        Called when no cmd_vel has been received for ``idle_timeout_s`` seconds.
        Disables wheel drivers to save energy.
        """
        self.get_logger().info('Idle timeout — disabling wheel drivers to save energy.')
        # Zero frequencies for wheels, keep non-wheel joints unchanged
        joint_msg = JointCommand()
        joint_msg.step_frequency = [0] * NUM_JOINTS
        for idx in WHEEL_INDICES:
            self._enable[idx] = False
        joint_msg.enable = list(self._enable)
        self._publisher.publish(joint_msg)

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
