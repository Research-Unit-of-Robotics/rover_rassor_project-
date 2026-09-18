#!/usr/bin/env python3
import asyncio
import struct
import zlib
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from livekit import rtc

class LiveKitDepthPublisher(Node):
    def __init__(self, room: rtc.Room):
        super().__init__('livekit_depth_publisher')
        self.room = room
        self.bridge = CvBridge()

        # Subscribe to native ROS 2 RealSense depth stream
        self.sub_depth = self.create_subscription(
            Image,
            '/camera/depth/image_rect_raw',
            self.depth_callback,
            10
        )
        self.get_logger().info("LiveKit Depth Publisher Node Active.")

    def depth_callback(self, msg: Image):
        try:
            # 1. Convert ROS Image message to 16-bit NumPy array (uint16 / 16UC1)
            cv_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
            height, width = cv_depth.shape

            # 2. Convert array to raw bytes
            raw_bytes = cv_depth.tobytes()

            # 3. Compress using zlib (lossless, high speed)
            compressed_bytes = zlib.compress(raw_bytes, level=1)

            # 4. Pack metadata header: Height (H), Width (H), Original Size (I)
            # Format: '!HH' = two unsigned 16-bit ints (4 bytes total header)
            header = struct.pack('!HH', height, width)
            payload = header + compressed_bytes

            # 5. Publish binary payload over LiveKit DataTrack
            asyncio.run_coroutine_threadsafe(
                self.room.local_participant.publish_data(
                    payload,
                    topic="camera_depth_raw",
                    reliable=True
                ),
                loop=asyncio.get_event_loop()
            )

        except Exception as e:
            self.get_logger().error(f"Failed to process and send depth frame: {e}")