#!/usr/bin/env python3
import struct
import zlib
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge

from livekit import rtc

class LiveKitDepthReceiver(Node):
    def __init__(self, room: rtc.Room):
        super().__init__('livekit_depth_receiver')
        self.room = room
        self.bridge = CvBridge()

        # Publishers for local SLAM & depthimage_to_laserscan stack
        self.pub_depth = self.create_publisher(Image, '/real/camera/depth/image_rect_raw', 10)
        
        # Register LiveKit DataTrack callback
        @self.room.on("data_received")
        def on_data_received(data_packet: rtc.DataPacket):
            if data_packet.topic == "camera_depth_raw":
                self.process_depth_packet(data_packet.data)

        self.get_logger().info("LiveKit Depth Receiver Node Active.")

    def process_depth_packet(self, payload: bytes):
        try:
            # 1. Unpack header (first 4 bytes: Height, Width)
            height, width = struct.unpack('!HH', payload[:4])
            compressed_data = payload[4:]

            # 2. Decompress zlib payload
            raw_bytes = zlib.decompress(compressed_data)

            # 3. Reconstruct uint16 NumPy array
            depth_array = np.frombuffer(raw_bytes, dtype=np.uint16).reshape((height, width))

            # 4. Convert NumPy array back to ROS 2 Image message
            ros_image_msg = self.bridge.cv2_to_imgmsg(depth_array, encoding='16UC1')
            ros_image_msg.header.stamp = self.get_clock().now().to_msg()
            ros_image_msg.header.frame_id = 'camera_depth_optical_frame'

            # 5. Publish to local topic
            self.pub_depth.publish(ros_image_msg)

        except Exception as e:
            self.get_logger().error(f"Failed to decompress LiveKit depth frame: {e}")