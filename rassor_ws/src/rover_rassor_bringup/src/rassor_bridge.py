#!/usr/bin/env python3
import rclpy 
from rclpy.node import Node 
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Int32MultiArray 
import math

class WheelKinematics(Node): 
    def __init__(self):
        super().__init__("wheel_kinematics_bridge")
        
        #Subscriber: TwistStamped from LiveKit node
        self.subscription = self.create_subscription(
            TwistStamped, 
            "/rover_rassor_controller/cmd_vel", 
            self.listener_callback, 
            10)  # Standard queue size
        
        #Publisher: Int32MultiArray for Micro-ROS bridge
        self.publisher_ = self.create_publisher(Int32MultiArray, "rover_rassor/cmd_vel", 10)

        # Robot physical constraints
        self.wheel_radius = 0.15       # meters
        self.track_width = 0.4545        # distance between left and right wheels (meters)
        self.steps_per_rev = 200       # full steps per rotation
        
        # Precompute conversion factor: (1 / circumference) * steps_per_rev
        self.mps_to_steps = self.steps_per_rev / (2.0 * math.pi * self.wheel_radius)

        self.get_logger().info("ROVER RASSOR 4-Wheel Kinematics node running.")
    
    def listener_callback(self, msg: TwistStamped):
        # Extract linear x and angular z velocities
        v_x = msg.twist.linear.x 
        omega_z = msg.twist.angular.z 

        # Differential Drive Kinematics (Center of mass to wheel tracks)
        v_left = v_x - (omega_z * self.track_width / 2.0)
        v_right = v_x + (omega_z * self.track_width / 2.0)

        # Convert linear velocity (m/s) to step frequency (steps/second)
        left_steps_s = round(v_left * self.mps_to_steps)
        right_steps_s = round(v_right * self.mps_to_steps)
    
        # Output array formatted for 4 Stepper Motors:
        # [Left_Front, Left_Rear, Right_Front, Right_Rear]
        msg_out = Int32MultiArray()
        msg_out.data = [
            int(left_steps_s),   # FL
            int(left_steps_s),   # RL
            int(right_steps_s),  # FR
            int(right_steps_s)   # RR
        ]
        
        self.publisher_.publish(msg_out)

def main(args=None):
    rclpy.init(args=args)
    node = WheelKinematics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()