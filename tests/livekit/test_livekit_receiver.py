#!/usr/bin/env python3
"""Standalone non-ROS LiveKit receiver and bandwidth/quality benchmark tool.

Connects to a LiveKit room using only `livekit`, `livekit-api`, `protobuf`,
`lz4`, `zstandard`, `numpy`, and `python-dotenv` (no ROS 2 dependencies).
"""

import argparse
import asyncio
from dataclasses import dataclass, field
import json
import os
import signal
import sys
import time
from typing import Any, Optional

from dotenv import load_dotenv
from livekit import api, rtc
import lz4.block
import numpy as np
import zstandard as zstd

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import rover_payload_pb2 as pb  # noqa: E402

COMPRESSION_NAMES = {
    pb.COMPRESSION_NONE: "NONE",
    pb.COMPRESSION_LZ4: "LZ4",
    pb.COMPRESSION_ZSTD: "ZSTD",
}

ENCODING_NAMES = {
    pb.ENCODING_UNKNOWN: "UNKNOWN",
    pb.ENCODING_16UC1: "16UC1",
    pb.ENCODING_32FC1: "32FC1",
}


def find_and_load_env(explicit_env: Optional[str]) -> Optional[str]:
    if explicit_env:
        if os.path.exists(explicit_env):
            load_dotenv(explicit_env, override=False)
            return explicit_env
        raise FileNotFoundError(f".env file not found: {explicit_env}")

    repo_root = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
    candidates = [
        os.path.join(os.getcwd(), ".env"),
        os.path.join(repo_root, "offboard_ws", ".env"),
        os.path.join(repo_root, "onboard_ws", ".env"),
    ]
    for path in candidates:
        if os.path.exists(path):
            load_dotenv(path, override=False)
            return path
    return None


def mint_or_load_token(room_name: str, identity: str) -> str:
    api_key = os.environ.get("LIVEKIT_API_KEY")
    api_secret = os.environ.get("LIVEKIT_API_SECRET")
    if api_key and api_secret:
        return (
            api.AccessToken(api_key, api_secret)
            .with_identity(identity)
            .with_grants(api.VideoGrants(room_join=True, room=room_name))
            .to_jwt()
        )
    token = os.environ.get("LIVEKIT_TOKEN")
    if token:
        return token
    raise RuntimeError("Missing LIVEKIT_API_KEY/LIVEKIT_API_SECRET or LIVEKIT_TOKEN")


def summarize_samples(values: list[float]) -> dict[str, float]:
    if not values:
        return {"mean": 0.0, "min": 0.0, "max": 0.0, "p95": 0.0, "std": 0.0}
    arr = np.asarray(values, dtype=np.float64)
    return {
        "mean": float(np.mean(arr)),
        "min": float(np.min(arr)),
        "max": float(np.max(arr)),
        "p95": float(np.percentile(arr, 95)),
        "std": float(np.std(arr)),
    }


@dataclass
class SeqTracker:
    received: int = 0
    first_seq: Optional[int] = None
    last_seq: Optional[int] = None
    out_of_order: int = 0

    def record(self, seq: int) -> None:
        self.received += 1
        if self.first_seq is None:
            self.first_seq = seq
            self.last_seq = seq
            return
        assert self.last_seq is not None
        if seq <= self.last_seq:
            self.out_of_order += 1
        else:
            self.last_seq = seq

    def summary(self) -> dict[str, Any]:
        if self.first_seq is None or self.last_seq is None or self.received == 0:
            return {
                "received": 0,
                "expected": 0,
                "dropped": 0,
                "drop_pct": 0.0,
                "out_of_order": 0,
            }
        expected = max(self.received, self.last_seq - self.first_seq + 1)
        dropped = max(0, expected - self.received)
        drop_pct = (100.0 * dropped / expected) if expected > 0 else 0.0
        return {
            "received": self.received,
            "expected": expected,
            "dropped": dropped,
            "drop_pct": round(drop_pct, 2),
            "out_of_order": self.out_of_order,
        }


@dataclass
class MetricsCollector:
    depth_scale_m: float = 0.001
    window_start: float = field(default_factory=time.monotonic)

    # Video
    video_frames: int = 0
    video_width: int = 0
    video_height: int = 0
    video_last_t: Optional[float] = None
    video_intervals_ms: list[float] = field(default_factory=list)
    video_has_user_ts: bool = False

    # Depth
    depth_frames: int = 0
    depth_width: int = 0
    depth_height: int = 0
    depth_encoding: str = ""
    depth_compression: str = ""
    depth_wire_bytes: list[float] = field(default_factory=list)
    depth_raw_bytes_total: int = 0
    depth_wire_bytes_total: int = 0
    depth_decomp_ms: list[float] = field(default_factory=list)
    depth_last_t: Optional[float] = None
    depth_intervals_ms: list[float] = field(default_factory=list)
    depth_valid_pcts: list[float] = field(default_factory=list)
    depth_medians_m: list[float] = field(default_factory=list)
    depth_seq: SeqTracker = field(default_factory=SeqTracker)

    # Telemetry
    telem_packets: int = 0
    imu_count: int = 0
    joint_count: int = 0
    telem_wire_bytes_total: int = 0
    telem_seq: SeqTracker = field(default_factory=SeqTracker)

    # Config
    config_packets: int = 0
    config_info: dict[str, Any] = field(default_factory=dict)

    def reset(self) -> None:
        self.window_start = time.monotonic()
        self.video_frames = 0
        self.video_last_t = None
        self.video_intervals_ms.clear()

        self.depth_frames = 0
        self.depth_wire_bytes.clear()
        self.depth_raw_bytes_total = 0
        self.depth_wire_bytes_total = 0
        self.depth_decomp_ms.clear()
        self.depth_last_t = None
        self.depth_intervals_ms.clear()
        self.depth_valid_pcts.clear()
        self.depth_medians_m.clear()
        self.depth_seq = SeqTracker()

        self.telem_packets = 0
        self.imu_count = 0
        self.joint_count = 0
        self.telem_wire_bytes_total = 0
        self.telem_seq = SeqTracker()

    def build_report(self) -> dict[str, Any]:
        elapsed = max(1e-6, time.monotonic() - self.window_start)
        d_wire = summarize_samples(self.depth_wire_bytes)
        d_decomp = summarize_samples(self.depth_decomp_ms)
        d_iat = summarize_samples(self.depth_intervals_ms)
        v_iat = summarize_samples(self.video_intervals_ms)

        ratio = (
            self.depth_raw_bytes_total / self.depth_wire_bytes_total
            if self.depth_wire_bytes_total > 0
            else 0.0
        )

        return {
            "elapsed_s": round(elapsed, 3),
            "video": {
                "frames": self.video_frames,
                "fps": round(self.video_frames / elapsed, 2),
                "resolution": f"{self.video_width}x{self.video_height}" if self.video_width else "n/a",
                "has_user_ts": self.video_has_user_ts,
                "iat_mean_ms": round(v_iat["mean"], 2),
                "iat_std_ms": round(v_iat["std"], 2),
                "iat_p95_ms": round(v_iat["p95"], 2),
            },
            "depth": {
                "frames": self.depth_frames,
                "fps": round(self.depth_frames / elapsed, 2),
                "resolution": f"{self.depth_width}x{self.depth_height}" if self.depth_width else "n/a",
                "encoding": self.depth_encoding or "n/a",
                "compression": self.depth_compression or "n/a",
                "wire_kb_mean": round(d_wire["mean"] / 1024.0, 2),
                "wire_kb_min": round(d_wire["min"] / 1024.0, 2),
                "wire_kb_max": round(d_wire["max"] / 1024.0, 2),
                "wire_kb_p95": round(d_wire["p95"] / 1024.0, 2),
                "raw_kb": round((self.depth_raw_bytes_total / self.depth_frames) / 1024.0, 2)
                if self.depth_frames
                else 0.0,
                "compression_ratio": round(ratio, 2),
                "bitrate_kbps": round((self.depth_wire_bytes_total * 8.0) / (elapsed * 1000.0), 1),
                "decomp_mean_ms": round(d_decomp["mean"], 3),
                "decomp_p95_ms": round(d_decomp["p95"], 3),
                "iat_mean_ms": round(d_iat["mean"], 2),
                "iat_std_ms": round(d_iat["std"], 2),
                "iat_p95_ms": round(d_iat["p95"], 2),
                "valid_pixel_pct": round(float(np.mean(self.depth_valid_pcts)), 1)
                if self.depth_valid_pcts
                else 0.0,
                "median_depth_m": round(float(np.mean(self.depth_medians_m)), 3)
                if self.depth_medians_m
                else 0.0,
                "seq": self.depth_seq.summary(),
            },
            "telemetry": {
                "packets": self.telem_packets,
                "imu_count": self.imu_count,
                "imu_fps": round(self.imu_count / elapsed, 2),
                "joint_count": self.joint_count,
                "joint_fps": round(self.joint_count / elapsed, 2),
                "bitrate_kbps": round((self.telem_wire_bytes_total * 8.0) / (elapsed * 1000.0), 1),
                "seq": self.telem_seq.summary(),
            },
            "config": {
                "packets": self.config_packets,
                **self.config_info,
            },
        }


def print_report(report: dict[str, Any], header: str = "LIVEKIT RECEIVER STATS") -> None:
    v = report["video"]
    d = report["depth"]
    t = report["telemetry"]
    c = report["config"]
    d_seq = d["seq"]
    t_seq = t["seq"]
    print(f"\n=== {header} ({report['elapsed_s']:.2f}s) ===")
    print(
        f"  VIDEO : {v['resolution']} | {v['fps']:.1f} FPS ({v['frames']} frames) | "
        f"IAT mean={v['iat_mean_ms']:.1f}ms jitter={v['iat_std_ms']:.1f}ms p95={v['iat_p95_ms']:.1f}ms | "
        f"user_ts={v['has_user_ts']}"
    )
    print(
        f"  DEPTH : {d['resolution']} {d['encoding']} [{d['compression']}] | "
        f"{d['fps']:.1f} FPS ({d['frames']} frames, drop={d_seq['drop_pct']:.2f}% ooo={d_seq['out_of_order']}) | "
        f"wire={d['wire_kb_mean']:.2f} KB (p95={d['wire_kb_p95']:.2f}, raw={d['raw_kb']:.2f}, {d['compression_ratio']:.2f}x) | "
        f"{d['bitrate_kbps']:.1f} kbps | decomp={d['decomp_mean_ms']:.2f}ms | "
        f"IAT jitter={d['iat_std_ms']:.1f}ms | valid={d['valid_pixel_pct']:.1f}% med={d['median_depth_m']:.2f}m"
    )
    print(
        f"  TELEM : IMU={t['imu_fps']:.1f} Hz ({t['imu_count']}) | Joint={t['joint_fps']:.1f} Hz ({t['joint_count']}) | "
        f"{t['bitrate_kbps']:.1f} kbps | drop={t_seq['drop_pct']:.2f}% ooo={t_seq['out_of_order']}"
    )
    if c.get("packets", 0) > 0:
        dc = c.get("depth_cam", {})
        rc = c.get("rgb_cam", {})
        print(
            f"  CONFIG: pkts={c['packets']} imu='{c.get('imu_frame_id', '')}' "
            f"depth_cam={dc.get('res', 'n/a')}(fx={dc.get('fx', 0):.1f}, scale={dc.get('scale', 0):.4f}) "
            f"rgb_cam={rc.get('res', 'n/a')}"
        )


async def video_task(
    track: rtc.Track,
    metrics: MetricsCollector,
    stop_event: asyncio.Event,
    gui_state: Optional[dict[str, Any]],
) -> None:
    stream = rtc.VideoStream(track, format=rtc.VideoBufferType.RGB24)
    try:
        async for ev in stream:
            if stop_event.is_set():
                break
            now = time.monotonic()
            frame = ev.frame
            metrics.video_frames += 1
            metrics.video_width = frame.width
            metrics.video_height = frame.height
            if ev.metadata is not None and getattr(ev.metadata, "user_timestamp_us", 0):
                metrics.video_has_user_ts = True
            if metrics.video_last_t is not None:
                metrics.video_intervals_ms.append((now - metrics.video_last_t) * 1000.0)
            metrics.video_last_t = now

            if gui_state is not None:
                rgb = np.frombuffer(frame.data, dtype=np.uint8).reshape((frame.height, frame.width, 3))
                gui_state["rgb"] = rgb.copy()
    except Exception as exc:
        if not stop_event.is_set():
            print(f"[video] stream error: {exc}", file=sys.stderr)
    finally:
        await stream.aclose()


async def depth_task(
    dt: rtc.RemoteDataTrack,
    metrics: MetricsCollector,
    stop_event: asyncio.Event,
    dump_raw_dir: Optional[str],
    dump_count: int,
    gui_state: Optional[dict[str, Any]],
) -> None:
    dt.set_pipeline_options(max_partial_frames=10)
    stream = dt.subscribe(buffer_size=64)
    dumped = 0
    zstd_decomp = zstd.ZstdDecompressor()
    df = pb.DepthFrame()

    if dump_raw_dir:
        os.makedirs(dump_raw_dir, exist_ok=True)

    try:
        async for f in stream:
            if stop_event.is_set():
                break
            now = time.monotonic()
            payload = f.payload
            wire_len = len(payload)

            df.Clear()
            df.ParseFromString(payload)

            t0 = time.perf_counter()
            if df.compression == pb.COMPRESSION_LZ4:
                raw_bytes = lz4.block.decompress(df.data, uncompressed_size=df.uncompressed_size)
            elif df.compression == pb.COMPRESSION_ZSTD:
                raw_bytes = zstd_decomp.decompress(df.data, max_output_size=df.uncompressed_size)
            else:
                raw_bytes = df.data
            decomp_ms = (time.perf_counter() - t0) * 1000.0

            metrics.depth_frames += 1
            metrics.depth_width = df.width
            metrics.depth_height = df.height
            metrics.depth_encoding = ENCODING_NAMES.get(df.encoding, "UNKNOWN")
            metrics.depth_compression = COMPRESSION_NAMES.get(df.compression, "UNKNOWN")
            metrics.depth_wire_bytes.append(float(wire_len))
            metrics.depth_raw_bytes_total += len(raw_bytes)
            metrics.depth_wire_bytes_total += wire_len
            metrics.depth_decomp_ms.append(decomp_ms)
            metrics.depth_seq.record(df.sequence_id)

            if metrics.depth_last_t is not None:
                metrics.depth_intervals_ms.append((now - metrics.depth_last_t) * 1000.0)
            metrics.depth_last_t = now

            if df.encoding == pb.ENCODING_16UC1 and df.width > 0 and df.height > 0:
                arr = np.frombuffer(raw_bytes, dtype=np.uint16).reshape((df.height, df.width))
                nz = arr[arr > 0]
                valid_pct = 100.0 * float(nz.size) / float(arr.size)
                metrics.depth_valid_pcts.append(valid_pct)
                if nz.size > 0:
                    metrics.depth_medians_m.append(float(np.median(nz)) * metrics.depth_scale_m)

                if dump_raw_dir and dumped < dump_count:
                    out_path = os.path.join(dump_raw_dir, f"depth_{dumped:04d}.npy")
                    np.save(out_path, arr.copy())
                    dumped += 1

                if gui_state is not None:
                    gui_state["depth"] = arr.copy()
    except Exception as exc:
        if not stop_event.is_set():
            print(f"[depth] stream error: {exc}", file=sys.stderr)
    finally:
        await stream.aclose()


async def telemetry_task(
    dt: rtc.RemoteDataTrack,
    metrics: MetricsCollector,
    stop_event: asyncio.Event,
) -> None:
    dt.set_pipeline_options(max_partial_frames=10)
    stream = dt.subscribe(buffer_size=64)
    telem = pb.VehicleTelemetry()
    try:
        async for f in stream:
            if stop_event.is_set():
                break
            telem.Clear()
            telem.ParseFromString(f.payload)
            metrics.telem_packets += 1
            metrics.telem_wire_bytes_total += len(f.payload)
            metrics.telem_seq.record(telem.sequence_id)
            if telem.HasField("imu"):
                metrics.imu_count += 1
            if len(telem.joint_position_rad) > 0:
                metrics.joint_count += 1
    except Exception as exc:
        if not stop_event.is_set():
            print(f"[telemetry] stream error: {exc}", file=sys.stderr)
    finally:
        await stream.aclose()


async def config_task(
    dt: rtc.RemoteDataTrack,
    metrics: MetricsCollector,
    stop_event: asyncio.Event,
) -> None:
    stream = dt.subscribe()
    cfg = pb.RobotConfig()
    try:
        async for f in stream:
            if stop_event.is_set():
                break
            cfg.Clear()
            cfg.ParseFromString(f.payload)
            metrics.config_packets += 1
            info: dict[str, Any] = {
                "imu_frame_id": cfg.imu_frame_id,
                "joint_count": len(cfg.joint_names),
            }
            if cfg.HasField("depth_camera"):
                dc = cfg.depth_camera
                if dc.depth_scale_m > 0:
                    metrics.depth_scale_m = dc.depth_scale_m
                info["depth_cam"] = {
                    "res": f"{dc.width}x{dc.height}",
                    "fx": round(dc.k[0], 2) if len(dc.k) == 9 else 0.0,
                    "fy": round(dc.k[4], 2) if len(dc.k) == 9 else 0.0,
                    "scale": round(dc.depth_scale_m, 6),
                }
            if cfg.HasField("rgb_camera"):
                rc = cfg.rgb_camera
                info["rgb_cam"] = {"res": f"{rc.width}x{rc.height}"}
            metrics.config_info = info
    except Exception as exc:
        if not stop_event.is_set():
            print(f"[config] stream error: {exc}", file=sys.stderr)
    finally:
        await stream.aclose()


async def run_receiver(args: argparse.Namespace) -> int:
    url = args.url or os.environ.get("LIVEKIT_URL")
    if not url:
        raise RuntimeError("Missing LIVEKIT_URL")
    token = mint_or_load_token(args.room, args.identity)

    metrics = MetricsCollector()
    stop_event = asyncio.Event()
    tasks: list[asyncio.Task[Any]] = []
    seen_data_sids: set[str] = set()
    gui_state: Optional[dict[str, Any]] = {} if args.gui else None

    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop_event.set)

    room = rtc.Room()

    @room.on("track_subscribed")
    def on_track_subscribed(track: rtc.Track, pub: rtc.RemoteTrackPublication, p: rtc.RemoteParticipant) -> None:
        if args.sender_identity and p.identity != args.sender_identity:
            return
        if track.kind == rtc.TrackKind.KIND_VIDEO:
            print(f"[room] subscribed video '{pub.name}' from '{p.identity}'")
            tasks.append(asyncio.create_task(video_task(track, metrics, stop_event, gui_state)))

    @room.on("data_track_published")
    def on_data_track_published(dt: rtc.RemoteDataTrack) -> None:
        if args.sender_identity and dt.publisher_identity != args.sender_identity:
            return
        sid = dt.info.sid
        if sid in seen_data_sids:
            return
        seen_data_sids.add(sid)
        name = dt.info.name
        print(f"[room] subscribed data '{name}' (sid={sid}) from '{dt.publisher_identity}'")
        if name == "depth":
            tasks.append(
                asyncio.create_task(
                    depth_task(dt, metrics, stop_event, args.dump_raw_dir, args.dump_count, gui_state)
                )
            )
        elif name == "joint_state":
            tasks.append(asyncio.create_task(telemetry_task(dt, metrics, stop_event)))
        elif name == "config":
            tasks.append(asyncio.create_task(config_task(dt, metrics, stop_event)))

    print(f"[room] connecting to {url} as '{args.identity}' (room='{args.room}')...")
    await room.connect(url, token)
    print(f"[room] connected (remote_participants={len(room.remote_participants)})")

    if args.warmup > 0:
        try:
            await asyncio.wait_for(stop_event.wait(), timeout=args.warmup)
        except asyncio.TimeoutError:
            pass

    if not stop_event.is_set():
        metrics.reset()
        print(f"[bench] warmup complete ({args.warmup:.1f}s); measuring...")

    cv2_mod = None
    if args.gui:
        import cv2 as cv2_mod  # lazy import only when requested

    measure_start = time.monotonic()
    last_report_t = measure_start
    try:
        while not stop_event.is_set():
            await asyncio.sleep(0.05)
            now = time.monotonic()
            if cv2_mod is not None and gui_state is not None:
                if "rgb" in gui_state:
                    cv2_mod.imshow("LiveKit RGB", cv2_mod.cvtColor(gui_state["rgb"], cv2_mod.COLOR_RGB2BGR))
                if "depth" in gui_state:
                    d_vis = np.clip(gui_state["depth"] / 25, 0, 255).astype(np.uint8)
                    cv2_mod.imshow("LiveKit Depth", cv2_mod.applyColorMap(d_vis, cv2_mod.COLORMAP_TURBO))
                if cv2_mod.waitKey(1) & 0xFF == ord("q"):
                    stop_event.set()
                    break

            if args.duration <= 0 and (now - last_report_t) >= args.report_interval:
                print_report(metrics.build_report(), header="LIVEKIT LIVE WINDOW")
                metrics.reset()
                last_report_t = now
            elif args.duration > 0 and (now - measure_start) >= args.duration:
                stop_event.set()
                break
    finally:
        stop_event.set()
        if cv2_mod is not None:
            cv2_mod.destroyAllWindows()
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        await room.disconnect()

    final_report = metrics.build_report()
    print_report(final_report, header="FINAL SUMMARY")
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as fp:
            json.dump(final_report, fp, indent=2)
        print(f"[bench] wrote JSON metrics to {args.json_out}")
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Standalone non-ROS LiveKit receiver & benchmark")
    parser.add_argument("--env", default=None, help="Path to .env file with LIVEKIT_* variables")
    parser.add_argument("--url", default=None, help="Override LIVEKIT_URL")
    parser.add_argument("--room", default="room-1", help="LiveKit room name (default: room-1)")
    parser.add_argument(
        "--identity",
        default=f"bench-receiver-{os.getpid()}",
        help="Receiver participant identity",
    )
    parser.add_argument(
        "--sender-identity",
        default=None,
        help="Only measure tracks published by this identity (e.g. robot-rassor)",
    )
    parser.add_argument("--warmup", type=float, default=2.0, help="Warmup seconds before measurement")
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Measurement duration in seconds (0 = continuous until Ctrl+C)",
    )
    parser.add_argument("--report-interval", type=float, default=3.0, help="Live report interval (s)")
    parser.add_argument("--json-out", default=None, help="Write final summary JSON to path")
    parser.add_argument("--dump-raw-dir", default=None, help="Dump decompressed depth .npy frames here")
    parser.add_argument("--dump-count", type=int, default=30, help="Max depth frames to dump")
    parser.add_argument("--gui", action="store_true", help="Show OpenCV RGB + Depth windows")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    env_path = find_and_load_env(args.env)
    if env_path:
        print(f"[env] loaded credentials from {env_path}")
    return asyncio.run(run_receiver(args))


if __name__ == "__main__":
    raise SystemExit(main())
