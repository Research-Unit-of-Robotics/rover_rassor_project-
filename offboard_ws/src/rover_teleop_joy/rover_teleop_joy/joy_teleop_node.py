#!/usr/bin/env python3
"""
Xbox One controller teleop node.

Subscribes to /joy (sensor_msgs/msg/Joy) and publishes
geometry_msgs/msg/TwistStamped to the diff_drive_controller cmd_vel topic.

Default mapping (Linux 'xpad' driver, ROS 2 joy_node):
  Axis 1 (Left stick vertical)   -> linear.x
  Axis 3 (Right stick horizontal)-> angular.z
  Button 5 (RB)                  -> deadman / enable switch
  Button 4 (LB)                  -> turbo (boost speed while held)

Safety: the robot only moves while the deadman button is held.
Releasing it (or losing the joystick connection) immediately
publishes a zero-velocity TwistStamped so the rover stops.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Joy
from geometry_msgs.msg import TwistStamped


class JoyTeleopNode(Node):
    def __init__(self):
        super().__init__('joy_teleop_node')

        # ---- Parameters ----
        self.declare_parameter('cmd_vel_topic', '/rover_base_controller/cmd_vel')
        self.declare_parameter('frame_id', 'base_link')

        self.declare_parameter('linear_axis', 1)      
        self.declare_parameter('angular_axis', 3)      
        self.declare_parameter('deadman_button', 5)     
        self.declare_parameter('turbo_button', 4)       

        self.declare_parameter('linear_scale', 1.0)     
        self.declare_parameter('angular_scale', 2.0)    
        self.declare_parameter('turbo_multiplier', 1.8)

        self.declare_parameter('require_deadman', True)
        self.declare_parameter('publish_rate_hz', 20.0)
        self.declare_parameter('joy_timeout_sec', 0.5)

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.frame_id = self.get_parameter('frame_id').value

        self.linear_axis = self.get_parameter('linear_axis').value
        self.angular_axis = self.get_parameter('angular_axis').value
        self.deadman_button = self.get_parameter('deadman_button').value
        self.turbo_button = self.get_parameter('turbo_button').value

        self.linear_scale = self.get_parameter('linear_scale').value
        self.angular_scale = self.get_parameter('angular_scale').value
        self.turbo_multiplier = self.get_parameter('turbo_multiplier').value

        self.require_deadman = self.get_parameter('require_deadman').value
        publish_rate_hz = self.get_parameter('publish_rate_hz').value
        self.joy_timeout_sec = self.get_parameter('joy_timeout_sec').value

        # ---- Publisher / Subscriber ----
        qos = QoSProfile(depth=10,
                          reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)

        self.cmd_pub = self.create_publisher(TwistStamped, cmd_vel_topic, qos)
        self.joy_sub = self.create_subscription(Joy, '/joy', self.joy_callback, qos)

        # ---- State ----
        self.latest_joy = None
        self.last_joy_time = self.get_clock().now()
        self.was_active = False # Track if we need to send a final stop command

        timer_period = 1.0 / publish_rate_hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f'joy_teleop_node started. Publishing TwistStamped on "{cmd_vel_topic}".'
        )

    def joy_callback(self, msg: Joy):
        self.latest_joy = msg
        self.last_joy_time = self.get_clock().now()

    def timer_callback(self):
        # 1. Check if joystick is stale
        joy_is_stale = (
            self.latest_joy is None or
            (self.get_clock().now() - self.last_joy_time).nanoseconds * 1e-9
            > self.joy_timeout_sec
        )

        if joy_is_stale:
            if self.was_active:
                # Send ONE final zero velocity command for safety, then stop publishing
                self.send_stop_command()
                self.was_active = False
            return # Drop out without publishing! Allows twist_mux to time out.

        joy = self.latest_joy

        # 2. Check deadman switch
        deadman_pressed = True
        if self.require_deadman:
            deadman_pressed = (
                len(joy.buttons) > self.deadman_button and
                joy.buttons[self.deadman_button] == 1
            )

        if not deadman_pressed:
            if self.was_active:
                # Send ONE final zero velocity command, then go silent
                self.send_stop_command()
                self.was_active = False
            return # Drop out! Allows twist_mux to time out.

        # If we got here, joystick is active and deadman is held!
        self.was_active = True

        turbo_pressed = (
            len(joy.buttons) > self.turbo_button and
            joy.buttons[self.turbo_button] == 1
        )
        scale_multiplier = self.turbo_multiplier if turbo_pressed else 1.0

        linear_val = 0.0
        if len(joy.axes) > self.linear_axis:
            linear_val = joy.axes[self.linear_axis] * self.linear_scale * scale_multiplier

        angular_val = 0.0
        if len(joy.axes) > self.angular_axis:
            angular_val = joy.axes[self.angular_axis] * self.angular_scale * scale_multiplier

        # Publish the active command
        twist_stamped = TwistStamped()
        twist_stamped.header.stamp = self.get_clock().now().to_msg()
        twist_stamped.header.frame_id = self.frame_id
        twist_stamped.twist.linear.x = linear_val
        twist_stamped.twist.angular.z = angular_val
        self.cmd_pub.publish(twist_stamped)

    def send_stop_command(self):
        stop_msg = TwistStamped()
        stop_msg.header.stamp = self.get_clock().now().to_msg()
        stop_msg.header.frame_id = self.frame_id
        self.cmd_pub.publish(stop_msg)
        self.get_logger().info("Joystick idle. Sent final stop and going silent.")


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_stop_command()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
