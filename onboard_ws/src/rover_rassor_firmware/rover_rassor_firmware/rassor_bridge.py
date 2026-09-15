#!/usr/bin/env python3
import rclpy 
from rclpy.node import Node 
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Int32MultiArray 
import math

class WheelKinematics(Node): 
    def __init__(self):
        super().__init__("wheel_kinematics_bridge")
        
        # 1. Subscriber
        self.subscription = self.create_subscription(
            TwistStamped, 
            "/unipolitov4_controller/cmd_vel", 
            self.listener_callback, 
            100)
        
        # 2. Publisher: uses Int32MultiArray
        self.publisher_ = self.create_publisher(Int32MultiArray, "raspberry_pi/cmd_vel", 10)

        # Robot physical constraints
        self.wheel_radius = 0.13       
        self.track_width = 0.3         
        self.steps_per_rev = 200       
        
        self.get_logger().info("Wheel Kinematics node started. Publishing Int32MultiArray to raspberry_pi/cmd_vel")
    
    def listener_callback(self, msg):
        # Extract linear x and angular z
        x = msg.twist.linear.x 
        z = msg.twist.angular.z 

        # Differential Drive Kinematics 
        v_left = x - (z * self.track_width / 2.0)
        v_right = x + (z * self.track_width / 2.0)

        # Convert m/s to steps/second 
        circumference = 2 * math.pi * self.wheel_radius
        
       
        left_steps_s = (v_left / circumference) * self.steps_per_rev
        right_steps_s = (v_right / circumference) * self.steps_per_rev
    
            

        # Prepare the Int32MultiArray message
        # msg_out.data expects a list of integers
        msg_out = Int32MultiArray()
        msg_out.data = [int(left_steps_s), int(right_steps_s)]
        
        # Publish the message
        self.publisher_.publish(msg_out)

        self.get_logger().info(f"Published Step Rates -> L: {msg_out.data[0]}, R: {msg_out.data[1]}")

def main():
    rclpy.init()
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