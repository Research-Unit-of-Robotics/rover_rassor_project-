#!/usr/bin/env python3
import asyncio
from collections import deque
import os
import signal
import sys
import threading
import time
from typing import Optional

# Fallback automático al virtualenv si livekit no está en el Python del sistema
try:
    import livekit
except ImportError:
    venv_site = os.path.expanduser("~/venvs/l515-livekit/lib/python3.12/site-packages")
    if os.path.exists(venv_site) and venv_site not in sys.path:
        sys.path.insert(0, venv_site)

import cv2
import lz4.block
try:
    import zstandard as zstd
except ImportError:
    zstd = None
import numpy as np
from dotenv import load_dotenv

# ROS 2 imports
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from builtin_interfaces.msg import Time as RosTime
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField, Imu, JointState
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
import sensor_msgs_py.point_cloud2 as pc2
import tf2_ros

# Protobuf import
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.append(SCRIPT_DIR)
import rover_payload_pb2

# LiveKit SDK
from livekit import rtc, api

# Cargar variables de entorno: primero local, luego offboard_ws
for env_candidate in [
    os.path.join(SCRIPT_DIR, ".env"),
    os.path.join(SCRIPT_DIR, "..", ".env"),
    os.path.join(os.path.expanduser("~/RUR/rover_rassor_project-/offboard_ws"), ".env"),
    os.path.expanduser("~/realsense-l515-support/.env")
]:
    if os.path.exists(env_candidate):
        load_dotenv(env_candidate, override=False)

LIVEKIT_URL = os.environ.get("LIVEKIT_URL")
LIVEKIT_TOKEN = os.environ.get("LIVEKIT_TOKEN")
LIVEKIT_API_KEY = os.environ.get("LIVEKIT_API_KEY")
LIVEKIT_API_SECRET = os.environ.get("LIVEKIT_API_SECRET")
LIVEKIT_ROOM = os.environ.get("LIVEKIT_ROOM", "room-1")
LIVEKIT_IDENTITY = os.environ.get("LIVEKIT_IDENTITY", "camera-receiver-pc")


class CameraReceiverNode(Node):
    def __init__(self):
        super().__init__("livekit_camera_receiver")

        # QoS Reliable para compatibilidad total con RViz2 y nodos SLAM
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Publicadores ROS 2
        self.pub_color = self.create_publisher(Image, "/camera/color/image_raw", sensor_qos)
        self.pub_color_info = self.create_publisher(CameraInfo, "/camera/color/camera_info", sensor_qos)
        self.pub_depth = self.create_publisher(Image, "/camera/depth/image_rect_raw", sensor_qos)
        self.pub_depth_info = self.create_publisher(CameraInfo, "/camera/depth/camera_info", sensor_qos)
        self.pub_points = self.create_publisher(PointCloud2, "/camera/depth/color/points", sensor_qos)
        self.pub_imu = self.create_publisher(Imu, "/camera/imu", sensor_qos)
        self.pub_joints = self.create_publisher(JointState, "/joint_states", sensor_qos)

        # Static TF Broadcaster para RViz2 y navegación
        self.tf_static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        self.publish_static_transforms()

        # Intrínsecos RealSense L515 por defecto (640x480)
        self.fx = 460.0
        self.fy = 460.0
        self.cx = 320.0
        self.cy = 240.0
        self.depth_scale = 0.001  # 1 mm = 0.001 m

        # Configuración IMU y articulaciones desde RobotConfig
        self.imu_frame_id = "imu_link"
        self.joint_names = []
        self.imu_ori_cov = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
        self.imu_gyr_cov = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        self.imu_acc_cov = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]

        # Sincronización de reloj por hardware timestamp_us
        self.clock_offset_us: Optional[int] = None
        self.last_sensor_ts_us: Optional[int] = None
        self.last_sensor_recv_us: Optional[int] = None
        self.ts_lock = threading.Lock()
        self.imu_ts_history = deque(maxlen=200)
        self.last_depth_ts_us: Optional[int] = None
        self.prev_depth_ts_us: Optional[int] = None
        self.last_imu_ts_us: Optional[int] = None
        self.sync_deltas_ms = deque(maxlen=50)

        # Buffer del último frame RGB para colorear la nube de puntos
        self.latest_rgb: Optional[np.ndarray] = None
        self.rgb_lock = threading.Lock()

        # Métricas
        self.depth_count = 0
        self.video_count = 0
        self.imu_count = 0
        self.last_log_time = time.time()

        self.get_logger().info("Nodo 'livekit_camera_receiver' inicializado (con sincronización timestamp_us LiDAR+IMU).")
        self.get_logger().info("Publicando en:")
        self.get_logger().info("  - /camera/color/image_raw (sensor_msgs/Image)")
        self.get_logger().info("  - /camera/depth/image_rect_raw (sensor_msgs/Image)")
        self.get_logger().info("  - /camera/depth/color/points (sensor_msgs/PointCloud2)")
        self.get_logger().info("  - /camera/imu (sensor_msgs/Imu)")

    def sensor_us_to_ros_time(self, timestamp_us: int) -> RosTime:
        """Convierte timestamp_us a builtin_interfaces/Time alineando ventana TF2."""
        now_ns = self.get_clock().now().nanoseconds
        now_us = now_ns // 1000
        if not timestamp_us or timestamp_us <= 0:
            msg = RosTime()
            msg.sec = int(now_ns // 1_000_000_000)
            msg.nanosec = int(now_ns % 1_000_000_000)
            return msg

        with self.ts_lock:
            if self.clock_offset_us is None:
                self.clock_offset_us = now_us - int(timestamp_us)
                self.get_logger().info(
                    f"[SYNC] Offset de reloj emisor->receptor calibrado: {self.clock_offset_us / 1e6:+.2f} s"
                )
            self.last_sensor_ts_us = int(timestamp_us)
            self.last_sensor_recv_us = now_us
            aligned_us = int(timestamp_us) + self.clock_offset_us

        msg = RosTime()
        msg.sec = int(aligned_us // 1_000_000)
        msg.nanosec = int((aligned_us % 1_000_000) * 1000)
        return msg

    def current_sensor_aligned_time(self) -> RosTime:
        """Interpola el reloj del sensor para frames RGB usando el último timestamp recibido."""
        now_ns = self.get_clock().now().nanoseconds
        now_us = now_ns // 1000
        with self.ts_lock:
            if self.clock_offset_us is not None and self.last_sensor_ts_us is not None and self.last_sensor_recv_us is not None:
                est_sensor_us = self.last_sensor_ts_us + max(0, now_us - self.last_sensor_recv_us)
                aligned_us = est_sensor_us + self.clock_offset_us
                msg = RosTime()
                msg.sec = int(aligned_us // 1_000_000)
                msg.nanosec = int((aligned_us % 1_000_000) * 1000)
                return msg
        msg = RosTime()
        msg.sec = int(now_ns // 1_000_000_000)
        msg.nanosec = int(now_ns % 1_000_000_000)
        return msg

    def publish_static_transforms(self):
        transforms = []
        now = self.get_clock().now().to_msg()

        # 1. base_link -> camera_link
        t_base_cam = TransformStamped()
        t_base_cam.header.stamp = now
        t_base_cam.header.frame_id = "base_link"
        t_base_cam.child_frame_id = "camera_link"
        t_base_cam.transform.translation.x = 0.2
        t_base_cam.transform.translation.y = 0.0
        t_base_cam.transform.translation.z = 0.3
        t_base_cam.transform.rotation.w = 1.0
        transforms.append(t_base_cam)

        # 2. camera_link -> camera_depth_optical_frame
        t_cam_depth = TransformStamped()
        t_cam_depth.header.stamp = now
        t_cam_depth.header.frame_id = "camera_link"
        t_cam_depth.child_frame_id = "camera_depth_optical_frame"
        t_cam_depth.transform.rotation.x = -0.5
        t_cam_depth.transform.rotation.y = 0.5
        t_cam_depth.transform.rotation.z = -0.5
        t_cam_depth.transform.rotation.w = 0.5
        transforms.append(t_cam_depth)

        # 3. camera_link -> camera_color_optical_frame
        t_cam_color = TransformStamped()
        t_cam_color.header.stamp = now
        t_cam_color.header.frame_id = "camera_link"
        t_cam_color.child_frame_id = "camera_color_optical_frame"
        t_cam_color.transform.rotation.x = -0.5
        t_cam_color.transform.rotation.y = 0.5
        t_cam_color.transform.rotation.z = -0.5
        t_cam_color.transform.rotation.w = 0.5
        transforms.append(t_cam_color)

        # 4. camera_link -> imu_link
        t_cam_imu = TransformStamped()
        t_cam_imu.header.stamp = now
        t_cam_imu.header.frame_id = "camera_link"
        t_cam_imu.child_frame_id = "imu_link"
        t_cam_imu.transform.rotation.w = 1.0
        transforms.append(t_cam_imu)

        self.tf_static_broadcaster.sendTransform(transforms)

    def update_config(self, cfg_proto):
        if cfg_proto.imu_frame_id:
            self.imu_frame_id = cfg_proto.imu_frame_id
        if len(cfg_proto.joint_names) > 0:
            self.joint_names = list(cfg_proto.joint_names)
        if len(cfg_proto.imu_orientation_cov) == 9:
            self.imu_ori_cov = [float(x) for x in cfg_proto.imu_orientation_cov]
        if len(cfg_proto.imu_angular_vel_cov) == 9:
            self.imu_gyr_cov = [float(x) for x in cfg_proto.imu_angular_vel_cov]
        if len(cfg_proto.imu_linear_acc_cov) == 9:
            self.imu_acc_cov = [float(x) for x in cfg_proto.imu_linear_acc_cov]
        if cfg_proto.HasField("depth_camera"):
            self.update_intrinsics(cfg_proto.depth_camera)

    def update_intrinsics(self, cam_info_proto):
        if len(cam_info_proto.k) == 9:
            self.fx = cam_info_proto.k[0]
            self.cx = cam_info_proto.k[2]
            self.fy = cam_info_proto.k[4]
            self.cy = cam_info_proto.k[5]
            if cam_info_proto.depth_scale_m > 0:
                self.depth_scale = cam_info_proto.depth_scale_m

    def create_camera_info(self, stamp, frame_id, width, height) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        info.width = width
        info.height = height
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0, 0.0, self.fy, self.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def publish_video_frame(self, rgb_data: bytes, width: int, height: int, timestamp_us: int = 0):
        stamp = self.sensor_us_to_ros_time(timestamp_us) if timestamp_us > 0 else self.current_sensor_aligned_time()
        frame_id = "camera_color_optical_frame"

        rgb_arr = np.frombuffer(rgb_data, dtype=np.uint8).reshape((height, width, 3))
        with self.rgb_lock:
            self.latest_rgb = rgb_arr.copy()

        img_msg = Image()
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = frame_id
        img_msg.height = height
        img_msg.width = width
        img_msg.encoding = "rgb8"
        img_msg.is_bigendian = False
        img_msg.step = width * 3
        img_msg.data = rgb_data

        self.pub_color.publish(img_msg)
        self.pub_color_info.publish(self.create_camera_info(stamp, frame_id, width, height))

        self.video_count += 1
        self._check_metrics()

    def publish_depth_frame(self, depth_raw_bytes: bytes, width: int, height: int, encoding_str: str, timestamp_us: int = 0):
        stamp = self.sensor_us_to_ros_time(timestamp_us)
        frame_id = "camera_depth_optical_frame"

        with self.ts_lock:
            self.prev_depth_ts_us = self.last_depth_ts_us
            self.last_depth_ts_us = int(timestamp_us)
            if self.imu_ts_history and timestamp_us > 0:
                closest_imu_us = min(self.imu_ts_history, key=lambda t: abs(t - timestamp_us))
                self.sync_deltas_ms.append((timestamp_us - closest_imu_us) / 1000.0)

        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = frame_id
        depth_msg.height = height
        depth_msg.width = width
        depth_msg.encoding = encoding_str
        depth_msg.is_bigendian = False
        bytes_per_pixel = 2 if encoding_str == "16UC1" else 4
        depth_msg.step = width * bytes_per_pixel
        depth_msg.data = depth_raw_bytes

        self.pub_depth.publish(depth_msg)
        self.pub_depth_info.publish(self.create_camera_info(stamp, frame_id, width, height))

        depth_np = np.frombuffer(depth_raw_bytes, dtype=np.uint16).reshape((height, width))
        with self.rgb_lock:
            rgb_copy = self.latest_rgb.copy() if self.latest_rgb is not None else None

        cloud_msg = self.generate_pointcloud(depth_np, stamp, frame_id, step=2, rgb_np=rgb_copy)
        if cloud_msg is not None:
            self.pub_points.publish(cloud_msg)

        self.depth_count += 1
        self._check_metrics()

    def publish_telemetry(self, telem_proto):
        ts_us = int(telem_proto.timestamp_us)
        stamp = self.sensor_us_to_ros_time(ts_us)

        if telem_proto.HasField("imu"):
            with self.ts_lock:
                self.last_imu_ts_us = ts_us
                if ts_us > 0:
                    self.imu_ts_history.append(ts_us)

            imu_msg = Imu()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = self.imu_frame_id
            imu_data = telem_proto.imu
            imu_msg.linear_acceleration.x = float(imu_data.linear_acceleration.x)
            imu_msg.linear_acceleration.y = float(imu_data.linear_acceleration.y)
            imu_msg.linear_acceleration.z = float(imu_data.linear_acceleration.z)
            imu_msg.angular_velocity.x = float(imu_data.angular_velocity.x)
            imu_msg.angular_velocity.y = float(imu_data.angular_velocity.y)
            imu_msg.angular_velocity.z = float(imu_data.angular_velocity.z)
            imu_msg.orientation.x = float(imu_data.orientation.x)
            imu_msg.orientation.y = float(imu_data.orientation.y)
            imu_msg.orientation.z = float(imu_data.orientation.z)
            imu_msg.orientation.w = float(imu_data.orientation.w)
            imu_msg.orientation_covariance = self.imu_ori_cov
            imu_msg.angular_velocity_covariance = self.imu_gyr_cov
            imu_msg.linear_acceleration_covariance = self.imu_acc_cov
            self.pub_imu.publish(imu_msg)
            self.imu_count += 1

        if len(telem_proto.joint_position_rad) > 0:
            js_msg = JointState()
            js_msg.header.stamp = stamp
            js_msg.name = self.joint_names if len(self.joint_names) == len(telem_proto.joint_position_rad) else [
                f"joint_{i}" for i in range(len(telem_proto.joint_position_rad))
            ]
            js_msg.position = [float(v) for v in telem_proto.joint_position_rad]
            js_msg.velocity = [float(v) for v in telem_proto.joint_velocity_rad_s]
            js_msg.effort = [float(v) for v in telem_proto.joint_effort_nm]
            self.pub_joints.publish(js_msg)

        self._check_metrics()

    def generate_pointcloud(self, depth_np: np.ndarray, stamp, frame_id: str, step: int = 2, rgb_np: Optional[np.ndarray] = None) -> Optional[PointCloud2]:
        h, w = depth_np.shape
        sub_depth = depth_np[::step, ::step]

        # Filtrar rango válido (20 cm a 6 m para L515)
        valid = (sub_depth > 150) & (sub_depth < 6000)
        if not np.any(valid):
            return None

        z = sub_depth[valid].astype(np.float32) * self.depth_scale

        u_indices = np.arange(0, w, step, dtype=np.float32)
        v_indices = np.arange(0, h, step, dtype=np.float32)
        uu, vv = np.meshgrid(u_indices, v_indices)

        x = (uu[valid] - self.cx) * z / self.fx
        y = (vv[valid] - self.cy) * z / self.fy

        header = Header(stamp=stamp, frame_id=frame_id)

        if rgb_np is not None:
            rh, rw = rgb_np.shape[:2]
            if (rh, rw) == (h, w):
                sub_rgb = rgb_np[::step, ::step]
            else:
                ry = np.clip((v_indices * (rh / float(h))).astype(np.int32), 0, rh - 1)
                rx = np.clip((u_indices * (rw / float(w))).astype(np.int32), 0, rw - 1)
                sub_rgb = rgb_np[np.ix_(ry, rx)]
            rgb_valid = sub_rgb[valid]
            r = rgb_valid[:, 0].astype(np.uint32)
            g = rgb_valid[:, 1].astype(np.uint32)
            b = rgb_valid[:, 2].astype(np.uint32)
            rgb_packed = (r << 16) | (g << 8) | b
            rgb_float = rgb_packed.view(np.float32)

            points = np.column_stack((x, y, z, rgb_float))
            fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            return pc2.create_cloud(header, fields, points)
        else:
            points = np.column_stack((x, y, z))
            return pc2.create_cloud_xyz32(header, points)

    def _check_metrics(self):
        now = time.time()
        elapsed = now - self.last_log_time
        if elapsed >= 3.0:
            fps_depth = self.depth_count / elapsed
            fps_video = self.video_count / elapsed
            fps_imu = self.imu_count / elapsed
            with self.ts_lock:
                d_ts = self.last_depth_ts_us
                i_ts = self.last_imu_ts_us
                step_ms = ((d_ts - self.prev_depth_ts_us) / 1000.0) if (d_ts and self.prev_depth_ts_us) else 0.0
                mean_delta_ms = float(np.mean(np.abs(self.sync_deltas_ms))) if self.sync_deltas_ms else None

            if mean_delta_ms is not None:
                sync_str = f"SYNC LiDAR↔IMU |Δt|={mean_delta_ms:.2f}ms (ts_lidar={d_ts} vs ts_imu={i_ts})"
            else:
                sync_str = f"LiDAR ts_us={d_ts} (Δ={step_ms:.1f}ms) | IMU: {self.imu_count} msg"

            self.get_logger().info(
                f"[STREAM] Profundidad {fps_depth:.1f} FPS | RGB {fps_video:.1f} FPS | IMU {fps_imu:.1f} FPS | {sync_str}"
            )
            self.depth_count = 0
            self.video_count = 0
            self.imu_count = 0
            self.last_log_time = now


async def livekit_worker(node: CameraReceiverNode, stop_event: asyncio.Event):
    token = None
    if LIVEKIT_API_KEY and LIVEKIT_API_SECRET:
        token = (
            api.AccessToken(LIVEKIT_API_KEY, LIVEKIT_API_SECRET)
            .with_identity(LIVEKIT_IDENTITY)
            .with_grants(api.VideoGrants(room_join=True, room=LIVEKIT_ROOM))
            .to_jwt()
        )
    elif LIVEKIT_TOKEN:
        token = LIVEKIT_TOKEN

    if not LIVEKIT_URL or not token:
        node.get_logger().error("Faltan credenciales de LiveKit (LIVEKIT_URL y LIVEKIT_TOKEN o LIVEKIT_API_KEY).")
        return

    room = rtc.Room()

    @room.on("participant_connected")
    def on_participant_connected(p: rtc.RemoteParticipant):
        node.get_logger().info(f"Participante conectado: {p.identity}")

    @room.on("track_subscribed")
    def on_track_subscribed(track: rtc.Track, pub: rtc.RemoteTrackPublication, p: rtc.RemoteParticipant):
        node.get_logger().info(f"Track de video suscrito: '{pub.name}' de {p.identity}")
        if track.kind == rtc.TrackKind.KIND_VIDEO:
            asyncio.create_task(video_stream_task(track, node, stop_event))

    @room.on("data_track_published")
    def on_data_track_published(dt: rtc.RemoteDataTrack):
        track_name = dt.info.name
        node.get_logger().info(f"DataTrack publicado: '{track_name}'")
        if track_name == "depth":
            asyncio.create_task(depth_data_task(dt, node, stop_event))
        elif track_name == "joint_state":
            asyncio.create_task(telemetry_data_task(dt, node, stop_event))
        elif track_name == "config":
            asyncio.create_task(config_data_task(dt, node, stop_event))

    node.get_logger().info(f"Conectando a LiveKit: {LIVEKIT_URL}...")
    await room.connect(LIVEKIT_URL, token)
    node.get_logger().info("Conectado exitosamente a LiveKit. Esperando streams de la Raspberry Pi / Rover...")

    for p in room.remote_participants.values():
        for dt in p.data_tracks.values() if hasattr(p, "data_tracks") else []:
            if dt.info.name == "depth":
                asyncio.create_task(depth_data_task(dt, node, stop_event))
            elif dt.info.name == "joint_state":
                asyncio.create_task(telemetry_data_task(dt, node, stop_event))
            elif dt.info.name == "config":
                asyncio.create_task(config_data_task(dt, node, stop_event))

    await stop_event.wait()
    node.get_logger().info("Desconectando de LiveKit...")
    await room.disconnect()


async def video_stream_task(track: rtc.Track, node: CameraReceiverNode, stop_event: asyncio.Event):
    stream = rtc.VideoStream(track, format=rtc.VideoBufferType.RGB24)
    try:
        async for ev in stream:
            if stop_event.is_set():
                break
            frame = ev.frame
            node.publish_video_frame(frame.data, frame.width, frame.height, 0)
    except Exception as e:
        node.get_logger().error(f"Excepción en stream de video: {e}")
    finally:
        await stream.aclose()


async def depth_data_task(dt: rtc.RemoteDataTrack, node: CameraReceiverNode, stop_event: asyncio.Event):
    stream = dt.subscribe()
    df_proto = rover_payload_pb2.DepthFrame()
    try:
        async for f in stream:
            if stop_event.is_set():
                break
            payload = f.payload
            df_proto.Clear()
            df_proto.ParseFromString(payload)

            if df_proto.compression == rover_payload_pb2.COMPRESSION_LZ4:
                raw_bytes = lz4.block.decompress(df_proto.data, uncompressed_size=df_proto.uncompressed_size)
            elif df_proto.compression == rover_payload_pb2.COMPRESSION_ZSTD:
                if zstd is None:
                    raise RuntimeError("Received ZSTD depth frame, but 'zstandard' Python package is not installed")
                raw_bytes = zstd.ZstdDecompressor().decompress(df_proto.data, max_output_size=df_proto.uncompressed_size)
            else:
                raw_bytes = df_proto.data

            encoding = "16UC1" if df_proto.encoding == rover_payload_pb2.ENCODING_16UC1 else "32FC1"
            node.publish_depth_frame(raw_bytes, df_proto.width, df_proto.height, encoding, int(df_proto.timestamp_us))
    except Exception as e:
        node.get_logger().error(f"Excepción en stream de profundidad: {e}")
    finally:
        await stream.aclose()


async def telemetry_data_task(dt: rtc.RemoteDataTrack, node: CameraReceiverNode, stop_event: asyncio.Event):
    stream = dt.subscribe()
    telem_proto = rover_payload_pb2.VehicleTelemetry()
    try:
        async for f in stream:
            if stop_event.is_set():
                break
            telem_proto.Clear()
            telem_proto.ParseFromString(f.payload)
            node.publish_telemetry(telem_proto)
    except Exception as e:
        node.get_logger().error(f"Excepción en stream de telemetría/IMU: {e}")
    finally:
        await stream.aclose()


async def config_data_task(dt: rtc.RemoteDataTrack, node: CameraReceiverNode, stop_event: asyncio.Event):
    stream = dt.subscribe()
    cfg_proto = rover_payload_pb2.RobotConfig()
    try:
        async for f in stream:
            if stop_event.is_set():
                break
            cfg_proto.Clear()
            cfg_proto.ParseFromString(f.payload)
            node.update_config(cfg_proto)
    except Exception as e:
        node.get_logger().error(f"Excepción en stream de configuración: {e}")
    finally:
        await stream.aclose()


def main():
    rclpy.init()
    node = CameraReceiverNode()

    loop = asyncio.new_event_loop()
    stop_event = asyncio.Event()

    def run_loop():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(livekit_worker(node, stop_event))

    t = threading.Thread(target=run_loop, daemon=True)
    t.start()

    def sig_handler(sig, frame):
        node.get_logger().info("Señal de parada recibida...")
        loop.call_soon_threadsafe(stop_event.set)

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        loop.call_soon_threadsafe(stop_event.set)
        t.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
