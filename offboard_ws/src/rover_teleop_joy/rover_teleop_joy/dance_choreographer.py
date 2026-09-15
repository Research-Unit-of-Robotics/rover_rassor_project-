import sys
import os
import subprocess
import threading
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

# Suppress pygame welcome message
os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = "hide"
import pygame

class DanceChoreographer(Node):
    def __init__(self):
        super().__init__('dance_choreographer')

        # ---- Parameters ----
        self.declare_parameter('music_path', 'path/to/your/song.mp3')
        self.declare_parameter('cmd_vel_topic', '/rover_base_controller/cmd_vel') 
        self.declare_parameter('publish_rate_hz', 20.0)

        self.music_path = self.get_parameter('music_path').value
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        publish_rate_hz = self.get_parameter('publish_rate_hz').value

        # ---- Publisher (TwistStamped) ----
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)

        # ---- Pure-Spin Z-Axis Timeline (36.5 Seconds Total) ----
        self.choreography = [
            (0.0,   0.0, 1.0, "Standing still... letting the beat build"),
            (0.0,   2.5, 3.0, "Swing Left (2 seconds)"),
            (0.0,  -2.5, 3.0, "Swing Right (2 seconds)"),
            (0.0,   2.5, 2.0, "Swing Left again (2 seconds)"),
            (0.0,  -2.5, 2.0, "Swing Right again (2 seconds)"),
            (0.0,   5.0, 6.0, "FULL SPIN LEFT! (6 seconds) "),
            (0.0,  -5.0, 6.0, "FULL SPIN RIGHT! (6 seconds) "),
            (0.0,   6.0, 1.0, "Snap Left!"),
            (0.0,  -6.0, 1.0, "Snap Right!"),
            (0.0,   6.0, 1.0, "Snap Left!"),
            (0.0,  -6.0, 1.0, "Snap Right!"),
            (0.0,   6.0, 1.0, "Snap Left!"),
            (0.0,  -6.0, 1.0, "Snap Right!"),
            (0.0,   6.0, 1.0, "Snap Left!"),
            (0.0,  -6.0, 1.5, "Snap Right! (Extra hold)"),
            (0.0,   1.5, 4.0, "Slow winding down outro spin")
        ]

        # ---- State variables ----
        self.current_move_idx = 0
        self.move_start_time = None
        self.dance_started = False
        self.keep_strobe_alive = True

        self.timer = self.create_timer(1.0 / publish_rate_hz, self.timer_callback)

        pygame.mixer.init()
        self.start_dance_sequence()

    def start_dance_sequence(self):
        if not os.path.exists(self.music_path):
            self.get_logger().error(f"Could not find MP3 file at: {self.music_path}")
            self.get_logger().warn("Starting dance without music!")
            self.dance_started = True
            self.move_start_time = self.get_clock().now()
            return

        try:
            pygame.mixer.music.load(self.music_path)
            self.get_logger().info(f"Loaded: {self.music_path}")
            pygame.mixer.music.play()
            
            self.dance_started = True
            self.move_start_time = self.get_clock().now()
            
            # Start the disco light strobe thread
            self.strobe_thread = threading.Thread(target=self.strobe_loop, daemon=True)
            self.strobe_thread.start()
            
            self.get_logger().info("Disco mode initialized!")
        except Exception as e:
            self.get_logger().error(f"Failed to play audio: {str(e)}")

    def strobe_loop(self):
        """Asynchronously triggers modern Gazebo commands to flash a dedicated light source"""
        # We target a specific 'disco_light' entity. 
        # Instead of targeting the global sun, we alter the properties of a spawned spotlight.
        red_cmd = ["gz", "service", "-s", "/world/default/set_parameter", 
                   "--reqtype", "gz.msgs.StringMsg", "--resptype", "gz.msgs.Boolean", "--timeout", "100", 
                   "--req", "data: \"light/disco_light/diffuse: 1.0 0.0 0.0 1.0\""]
        
        blue_cmd = ["gz", "service", "-s", "/world/default/set_parameter", 
                    "--reqtype", "gz.msgs.StringMsg", "--resptype", "gz.msgs.Boolean", "--timeout", "100", 
                    "--req", "data: \"light/disco_light/diffuse: 0.0 0.0 1.0 1.0\""]
        
        # First, spawn a strong spotlight directly over the center of the house space
        spawn_light_cmd = [
            "gz", "service", "-s", "/world/default/create",
            "--reqtype", "gz.msgs.EntityFactory", "--resptype", "gz.msgs.Boolean", "--timeout", "500",
            "--req", "light { name: 'disco_light' type: SPOT diffuse { r: 1 g: 0 b: 0 a: 1 } specular { r: 1 g: 1 b: 1 a: 1 } direction { x: 0 y: 0 z: -1 } spot_inner_angle: 0.5 spot_outer_angle: 1.0 attenuation { constant: 1.0 linear: 0.01 quadratic: 0.001 } range: 20 } pose { position { x: 0.0 y: 0.0 z: 4.5 } }"
        ]
        
        try:
            subprocess.Popen(spawn_light_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(0.5) # Let Gazebo register the new light entity
        except Exception as e:
            self.get_logger().error(f"Could not spawn disco light entity: {e}")

        toggle = True
        while self.keep_strobe_alive and rclpy.ok():
            try:
                cmd = red_cmd if toggle else blue_cmd
                subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                toggle = not toggle
                time.sleep(0.26) # 230 BPM rhythm
            except Exception:
                pass

    def timer_callback(self):
        if not self.dance_started:
            return

        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = "base_link"

        if self.current_move_idx >= len(self.choreography):
            self.cmd_pub.publish(twist_msg) 
            self.get_logger().info("Choreography finished! Thank you, thank you!")
            self.cleanup_disco()
            raise SystemExit  

        linear_x, angular_z, duration, move_name = self.choreography[self.current_move_idx]

        now = self.get_clock().now()
        elapsed = (now - self.move_start_time).nanoseconds * 1e-9

        if elapsed >= duration:
            self.current_move_idx += 1
            self.move_start_time = now
            self.get_logger().info(f"Next move: {move_name if self.current_move_idx < len(self.choreography) else 'Finish'}")
            return

        twist_msg.twist.linear.x = linear_x
        twist_msg.twist.angular.z = angular_z
        self.cmd_pub.publish(twist_msg)

    def cleanup_disco(self):
        self.keep_strobe_alive = False
        pygame.mixer.music.stop()
        
        # Completely remove the disco light entity when dance finishes to clean up the room
        remove_light_cmd = [
            "gz", "service", "-s", "/world/default/remove",
            "--reqtype", "gz.msgs.Entity", "--resptype", "gz.msgs.Boolean", "--timeout", "500",
            "--req", "name: 'disco_light' type: LIGHT"
        ]
        subprocess.Popen(remove_light_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

def main(args=None):
    rclpy.init(args=args)
    node = DanceChoreographer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.cleanup_disco()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()