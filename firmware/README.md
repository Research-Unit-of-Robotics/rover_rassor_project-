# RASSOR MCU Firmware

ESP-IDF firmware for the RASSOR rover's microcontroller. It runs **micro-ROS** on an **ESP32**, bridging the ROS 2 compute stack to stepper-motor joints via I²C peripherals and RMT-based S-curve/uniform step-pulse generation.

---

## Overview

```
ROS 2 Host  <──UART (921600 baud)──>  ESP32 (micro-ROS agent)
                                            │
                                      micro_ros_task (prio 5, 20 kB)
                                      ├── subscribes  /joint_commands       (rassor_interfaces/JointCommands)
                                      ├── publishes   /joint_states         (sensor_msgs/JointState, 10 Hz)
                                      ├── publishes   /imu/data_raw         (sensor_msgs/Imu, 100 Hz*)
                                      ├── serves      /reset_wheel_odometry (std_srvs/Trigger)
                                      └── publishes   /rosout               (rcl_interfaces/Log, optional)
                                            │
                                      per-joint mailboxes (size 1) + task notifications
                                            │
                                      joint_task (prio 6, 4 kB)
                                      ├── motion_profile        – trapezoidal / triangular / reversal planning
                                      ├── stepper_motor_encoder – RMT double-buffered S-curve & uniform encoders
                                      ├── PCF8575               – 16-bit I/O expander (EN / DIR pins)
                                      ├── TCA9548A              – 8-channel I²C multiplexer
                                      ├── AS5600                – 12-bit magnetic angle encoder
                                      └── ADXL345               – 3-axis accelerometer
```

*\*`/imu/data_raw` publishing and AS5600 encoder reads are controlled by compile-time flags (`ENABLE_IMU_PUBLISH` and `ENABLE_ENCODER_READS`) in [main.c](main/main.c).*

### FreeRTOS Tasks

| Task | Priority | Stack | Role |
|---|---|---|---|
| `micro_ros_task` | 5 | 20 kB | micro-ROS agent state machine, executor spin loop, timers, watchdog, async log drain |
| `joint_task` | 6 | 4 kB | I²C peripheral init, synchronized multi-pass motion planning, RMT step execution |

---

## Hardware

### I²C Bus (`I2C_NUM_0`, external pull-ups)

| Signal | GPIO |
|---|---|
| I²C SDA | GPIO 21 |
| I²C SCL | GPIO 22 |

| Device | Default Address | Speed | Role |
|---|---|---|---|
| PCF8575 | `0x20` (auto-probed `0x20–0x27`) | 100 kHz | Driver enable (active-low) & direction pins |
| TCA9548A | `0x70` | 100 kHz | Encoder I²C multiplexer |
| AS5600 | `0x36` | 100 kHz | 12-bit magnetic angle encoder |
| ADXL345 | `0x1D` | 400 kHz | 3-axis accelerometer (±2 g, full-res, 100 Hz ODR) |

### Joint Pinout (`robot_joints[]` in `main/main.c`)

| Index | Name | Driver | STEP GPIO (RMT) | PCF8575 EN | PCF8575 DIR | TCA Mux Ch |
|---|---|---|---|---|---|---|
| 0 | `FR_WHEEL` | Driver 1 | GPIO 12 | P5 | P10 | 0 |
| 1 | `FL_WHEEL` | Driver 0 | GPIO 13 | P4 | P8 | 0 |
| 2 | `RR_WHEEL` | Driver 3 | GPIO 27 | P7 | P11 | 0 |
| 3 | `RL_WHEEL` | Driver 2 | GPIO 14 | P6 | P9 | 0 |

---

## ROS 2 Interface

The firmware registers itself as **`rassor_mcu_node`** in the default namespace.

### Published Topics

| Topic | Type | QoS | Rate | Description |
|---|---|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Best-Effort | 10 Hz | Accumulated wheel position (rad) for all configured joints |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Best-Effort | 100 Hz | Linear acceleration (m/s²) from ADXL345 (`frame_id: imu_link`); gated by `ENABLE_IMU_PUBLISH` |
| `/rosout` | `rcl_interfaces/msg/Log` | Reliable | On demand | Firmware logs when `CONFIG_ENABLE_MICROROS_LOGGING=y` |

### Subscribed Topics

| Topic | Type | QoS | Description |
|---|---|---|---|
| `/joint_commands` | `rassor_interfaces/msg/JointCommands` | Best-Effort | Batch of up to 8 per-joint motion commands |

### Services

| Service | Type | Description |
|---|---|---|
| `/reset_wheel_odometry` | `std_srvs/srv/Trigger` | Resets accumulated `total_rad` and `velocity_rad_s` to `0.0` for all joints |

### Custom Messages (`rassor_interfaces`)

**`JointCommands.msg`**
```
JointCommand[<=8] commands   # Array of JointCommand messages (max 8 joints)
```

**`JointCommand.msg`**
```
uint8  joint_id         # Index into robot_joints[]
int32  step_frequency   # Target step frequency (Hz); sign = direction (+fwd / -rev)
uint32 steps            # Target displacement in steps (0 = continuous velocity mode)
bool   enable           # true = drive, false = decelerate & disable driver
```

- **Velocity mode**: `steps == 0` and `step_frequency != 0` plans continuous motion (`INT32_MAX` steps) monitored by the per-joint watchdog.
- **Position mode**: `steps > 0` executes the exact step displacement with acceleration, cruise, and deceleration phases.
- **Stop**: `step_frequency == 0` or `enable == false` decelerates smoothly to rest and disables the driver when `enable == false`.

---

## Motion Control & Safety

- **Synchronized multi-pass update**: Incoming commands land in per-joint size-1 FreeRTOS mailboxes (`xQueueOverwrite`, latest-command-wins). `joint_task` processes all updated joints in lockstep:
  1. Deduplication (15 Hz hysteresis in velocity mode to filter joystick jitter)
  2. Kinematic profile calculation (`motion_profile_calculate`)
  3. Double-buffered RMT curve pre-calculation (`joint_precalculate_curve`)
  4. Epoch-based non-blocking RMT abort (`joint_abort_nonblocking`)
  5. Phase transition & RMT transmission (`joint_execute_movement`)
- **Safe direction reversal**: Commanding the opposite direction while moving automatically decelerates to `min_frequency_hz`, flips the PCF8575 `DIR` pin, and replans into the new direction.
- **Watchdog & disconnect handling**:
  - A per-joint command watchdog (`COMMAND_TIMEOUT_MS` in `main/main.c`) stops any joint in velocity mode whose command stream goes silent.
  - On micro-ROS agent disconnect, `safety_stop()` immediately commands all joints to stop and disable, then tears down ROS entities and polls until the agent returns.

---

## Components

| Component | Path | Description |
|---|---|---|
| `adxl345` | `components/adxl345/` | I²C driver for the ADXL345 3-axis accelerometer |
| `as5600` | `components/as5600/` | I²C driver for the AS5600 12-bit magnetic angle encoder |
| `joint` | `components/joint/` | Joint abstraction: RMT lifecycle, motion state machine, odometry tracking, I²C EN/DIR |
| `motion_profile` | `components/motion_profile/` | Trapezoidal, triangular, overspeed-clamped, and reversal step profile planner |
| `pcf8575` | `components/pcf8575/` | I²C driver for the PCF8575 16-bit I/O expander with address probing & bus-reset recovery |
| `stepper_motor_encoder` | `components/stepper_motor_encoder/` | Custom RMT encoders for S-curve acceleration/deceleration and uniform cruising with epoch abort |
| `tca9548a` | `components/tca9548a/` | I²C driver for the TCA9548A 8-channel I²C multiplexer |
| `uros_utils` | `components/uros_utils/` | Custom ESP32 UART serial transport (921600 baud) and async-safe `/rosout` logger |

---

## Logging

Logging is configured at compile time via **menuconfig** (`idf.py menuconfig` → *Micro-ROS Log*) and `sdkconfig.defaults`:

| Kconfig Option | `sdkconfig.defaults` | Description |
|---|---|---|
| `CONFIG_ENABLE_MICROROS_LOGGING` | `y` | Enable `/rosout` publisher |
| `CONFIG_SAFE_LOG_LEVEL` | `1` (`ERROR`) | Minimum compiled-in level (`0` = None … `5` = Verbose) |
| `CONFIG_UROS_LOG_QUEUE_SIZE` | `20` | Async queue depth for inter-task log messages |

Two macro families are provided in `uros_logger.h`:
- **`UROS_LOG{E,W,I,D}`** — synchronous; call only from `micro_ros_task`.
- **`ASYNC_SAFE_LOG{E,W,I,D}`** — enqueues to a FreeRTOS queue drained by `micro_ros_task`; safe from `joint_task`.

When `CONFIG_ENABLE_MICROROS_LOGGING=n`, all macros compile to no-ops.

---

## Dependencies

| Dependency | Version |
|---|---|
| ESP-IDF | `6.2.0` (CMake ≥ 3.24) |
| `micro-ros/micro_ros_espidf_component` | `>=27.0.0-rolling.0` (pinned in `dependencies.lock`) |

micro-ROS transport and XRCE-DDS entity limits are configured in `app-colcon.meta` (`-DRMW_UXRCE_TRANSPORT=custom`).

---

## Build & Flash

### Prerequisites

- ESP-IDF installed and sourced.
- A micro-ROS agent running on the host connected via UART (`UART0`, `921600` baud).

### Build & Flash

```bash
# 1. Source ESP-IDF
source $IDF_PATH/export.sh

# 2. Configure (optional — defaults live in sdkconfig.defaults)
idf.py menuconfig

# 3. Build
idf.py build

# 4. Flash
idf.py flash
```

### Running the micro-ROS Agent (host side)

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
```

Once the agent is running and the ESP32 boots, `rassor_mcu_node` appears in the ROS 2 graph within ~1 second.

---

## Project Structure

```
firmware/
├── app-colcon.meta              # micro-ROS colcon metadata (UART transport & entity limits)
├── CMakeLists.txt               # Top-level ESP-IDF project
├── dependencies.lock            # Pinned component versions
├── sdkconfig.defaults           # Default SDK configuration
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml        # Component Manager manifest
│   ├── Kconfig.projbuild        # menuconfig options for logging
│   └── main.c                   # Application entry point, ROS entities & FreeRTOS tasks
├── components/
│   ├── adxl345/                 # ADXL345 accelerometer driver
│   ├── as5600/                  # AS5600 magnetic encoder driver
│   ├── joint/                   # Joint abstraction & motion state machine
│   ├── motion_profile/          # Kinematic motion profile planner
│   ├── pcf8575/                 # PCF8575 I/O expander driver
│   ├── stepper_motor_encoder/   # RMT S-curve & uniform step-pulse encoders
│   ├── tca9548a/                # TCA9548A I²C mux driver
│   └── uros_utils/              # Serial transport & micro-ROS logger
└── extra_ros_packages/
    └── common_msgs -> ../../common_msgs   # Custom rassor_interfaces messages
```
