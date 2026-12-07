# Standalone Non-ROS LiveKit Receiver & Benchmark Suite

`tests/livekit/` receives and benchmarks all LiveKit streams (`camera` video, `depth`, `joint_state` telemetry, and `config`) directly on a local PC **without ROS 2**, `rclpy`, or ROS message packages.

## Setup (Any PC, No ROS 2 Required)

```bash
python3 -m venv .venv
.venv/bin/pip install -r tests/livekit/requirements.txt
```

Credentials are loaded automatically from `./.env`, `offboard_ws/.env`, or `onboard_ws/.env` (or pass `--env /path/to/.env`). When `LIVEKIT_API_KEY` and `LIVEKIT_API_SECRET` are present, the script mints a fresh per-run JWT so it never collides with `robot-rassor`'s identity.

## Usage

```bash
# Continuous live telemetry/bandwidth dashboard (Ctrl+C to stop)
.venv/bin/python tests/livekit/test_livekit_receiver.py --sender-identity robot-rassor

# Fixed 10-second benchmark window after 2-second warmup, saving JSON metrics
.venv/bin/python tests/livekit/test_livekit_receiver.py \
  --sender-identity robot-rassor \
  --warmup 2 --duration 10 \
  --json-out /tmp/livekit_bench.json

# Optional OpenCV RGB + Depth visualization (requires opencv-python compatible with numpy)
.venv/bin/python tests/livekit/test_livekit_receiver.py --sender-identity robot-rassor --gui
```

---

## Empirical Benchmark Results (Intel RealSense L515 + LiveKit Cloud)

Measured on `thinkpad` over LiveKit Cloud (`wss://...`) with the RealSense L515 streaming `640x480@15` RGB (`rgb8`) and `320x240@30` depth (`16UC1`), plus `200 Hz` accel / `100 Hz` gyro IMU.

### 1. Live End-to-End Runs (Sender CPU, Receiver FPS, Wire Bitrate, Drop Rate)

| Case | Video Codec | Depth Res | Comp | Depth Target / Rx FPS | Depth Drop % | Wire KB | Depth kbps | IMU Rx Hz (Drop %) | Sender CPU % |
|:---|:---|:---|:---|---:|---:|---:|---:|---:|---:|
| `cfg1_lz4_full_10fps` | `vp8` 1500k | `320x240` (`dec=1`) | `lz4` (shift=0) | 10.0 / 0.0 FPS | 100%* | — | 0.0 | 8.4 Hz (65.8%) | 83.7% |
| `cfg2_lz4fast_q2_full_10fps` | `vp8` 1200k | `320x240` (`dec=1`) | `lz4_fast` (shift=2, 6m) | 10.0 / 0.5 FPS | 87.0% | 32.43 | 132.0 | 5.3 Hz (78.7%) | 85.7% |
| `cfg3_zstd1_q2_full_10fps` | `vp8` 1200k | `320x240` (`dec=1`) | `zstd` L1 (shift=2, 6m) | 10.0 / 5.6 FPS | 34.6% | 18.91 | 870.8 | 14.7 Hz (39.9%) | 84.8% |
| `cfg7_video_vp9` | `vp9` 1000k | `320x240` (`dec=1`) | `zstd` L1 (shift=2, 6m) | 10.0 / 5.3 FPS | 39.6% | 19.30 | 836.9 | 15.7 Hz (36.2%) | 90.0% |
| `cfg6_video_h264` | `h264` 1200k | `320x240` (`dec=1`) | `zstd` L1 (shift=2, 6m) | 10.0 / 8.2 FPS | 9.1% | 19.19 | 1297.4 | 17.8 Hz (25.0%) | 82.1% |
| `cfg4_dec2_15fps_lz4fast` | `vp8` 1200k | `160x120` (`dec=2`) | `lz4_fast` (shift=2, 6m) | 15.0 / 14.1 FPS | 6.6% | 8.43 | 970.1 | 10.1 Hz (55.8%) | 81.8% |
| `cfg5_dec2_15fps_zstd1` | `vp8` 1200k | `160x120` (`dec=2`) | `zstd` L1 (shift=2, 6m) | 15.0 / 14.9 FPS | **0.0%** | 6.12 | 744.7 | 12.1 Hz (51.3%) | 84.0% |
| `exp_dec2_lz4fast_10fps` | `vp8` 1200k | `160x120` (`dec=2`) | `lz4_fast` (shift=2, 6m) | 10.0 / 9.9 FPS | **0.0%** | 8.77 | 712.9 | 16.2 Hz (18.3%) | 85.2% |
| **`exp_dec2_zstd1_10fps`** | **`vp8` 1200k** | **`160x120` (`dec=2`)** | **`zstd` L1 (shift=2, 6m)** | **10.0 / 9.9 FPS** | **1.6%** | **6.06** | **491.8** | **18.7 Hz (6.6%)** | **84.3%** |

\* In `cfg1` (`max_partial_frames=1` before pipeline tuning), 25–35 KB multi-packet depth frames stalled reassembly completely.

### 2. Offline Compression & Quantization Matrix (19 Non-Empty L515 Frames)

| Decimation | Range Cut | Shift | Compressor | Wire KB | Ratio | 10 FPS kbps | Enc us | Dec us | RMSE (mm) |
|---:|---:|---:|:---|---:|---:|---:|---:|---:|---:|
| `1` (`320x240`) | `0` | `0` | `none` | 150.00 | 1.00x | 12288.0 | 0 | 0 | 0.00 |
| `1` (`320x240`) | `0` | `0` | `lz4_default` | 25.46 | 5.89x | 2085.3 | 162 | 100 | 0.00 |
| `1` (`320x240`) | `6000` | `2` | `lz4_fast_4` | 22.76 | 6.59x | 1864.5 | 77 | 31 | 1.93 |
| `1` (`320x240`) | `6000` | `2` | `zstd_1` | 13.93 | 10.77x | 1141.0 | 220 | 64 | 1.93 |
| `2` (`160x120`) | `6000` | `0` | `lz4_fast_4` | 7.13 | 5.26x | 584.4 | 16 | 7 | 0.00 |
| **`2` (`160x120`)** | **`6000`** | **`2`** | **`zstd_1`** | **4.44** | **8.45x** | **363.6** | **45** | **20** | **1.93** |
| `2` (`160x120`) | `6000` | `4` | `zstd_1` | 3.11 | 12.07x | 254.4 | 50 | 22 | 9.13 |
| `4` (`80x60`) | `6000` | `2` | `zstd_1` | 1.32 | 7.09x | 108.4 | 21 | 8 | 1.93 |

### Why the Selected Defaults Are Optimal

- **`depth_decimation: 2` (`160x120`) + `depth_max_fps: 10.0`**: Full `320x240` frames (`19–32 KB`) trigger severe WebRTC DataTrack loss (`34%–87%`) over LiveKit Cloud, while `decimation=4` (`80x60`) leaves only `40x30` points after `livekit_camera_receiver.py`'s `step=2` pointcloud decimation. `decimation=2` (`160x120`) keeps 4× denser geometry and cuts frame size to `~4.4–6.1 KB`, dropping packet loss to `0%–1.6%`.
- **`depth_compression: 'zstd'` (`depth_zstd_level: 1`) + `depth_quantize_shift: 2` + `depth_max_range_mm: 6000`**: `zstd` level 1 takes only `45 us/frame` (`0.45 ms/s` at 10 FPS) while cutting depth bitrate by `~31%` vs `lz4_fast` (`491.8 kbps` vs `712.9 kbps` live). A 2-bit shift (4 mm step) stays well below the L515's ~5 mm hardware depth noise floor (`RMSE = 1.93 mm`).
- **`imu_max_fps: 20.0`**: Reduces `joint_state` DataTrack drop rate from `38%–78%` down to `6.6%` while providing smooth 19 Hz IMU updates.
- **`video_codec: 'vp8'`, `video_max_bitrate_kbps: 1200`, `video_max_fps: 15.0`**: Achieved steady `15.0 FPS` with `1.6–2.9 ms` inter-arrival jitter, lower CPU than `vp9` (`84%` vs `90%`), and universal WebRTC/browser compatibility.
