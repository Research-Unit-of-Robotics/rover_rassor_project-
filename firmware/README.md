# RASSOR MCU Firmware

ESP-IDF firmware for the RASSOR rover's microcontroller. It runs **micro-ROS** on an **ESP32**, bridging the ROS 2 compute stack to stepper-motor joints via I²C peripherals and RMT-based PWM generation.

---

## Overview

```
ROS 2 Host  <──UART──>  ESP32 (micro-ROS agent)
                              │
                        micro_ros_task
                        ├── subscribes  /joint_commands  (rassor_interfaces/JointCommand)
                        └── publishes   /joint_states    (sensor_msgs/JointState)
                              │
                        joint_task  (FreeRTOS, notified by micro_ros_task)
                        ├── AS5600  – magnetic angle encoder  (I²C)
                        ├── TCA9548A – I²C multiplexer
                        ├── PCF8575 – I/O expander (enable / direction pins)
                        └── RMT     – step-pulse PWM generation per joint
```

Two FreeRTOS tasks coordinate through **task notifications**:

| Task | Priority | Stack | Role |
|---|---|---|---|
| `micro_ros_task` | 5 | 20 kB | micro-ROS spin loop, publisher, watchdog |
| `joint_task` | 6 | 4 kB | hardware I²C + RMT control |

---

## Hardware

| Signal | GPIO |
|---|---|
| I²C SDA | GPIO 21 |
| I²C SCL | GPIO 22 |
| Joint 0 STEP | GPIO 12 |
| Joint 1 STEP | GPIO 13 |
| Joint 2 STEP | GPIO 14 |
| Joint 3 STEP | GPIO 27 |

Direction and enable signals are driven through the **PCF8575** I/O expander. Encoder multiplexing uses the **TCA9548A**.

---

## ROS 2 Interface

### Published Topics

| Topic | Type | Rate | Description |
|---|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | 10 Hz | Position (rad) of all joints |

### Subscribed Topics

| Topic | Type | Description |
|---|---|---|
| `/joint_commands` | `rassor_interfaces/JointCommand` | Target step frequency and enable per joint |

### Custom Message — `rassor_interfaces/JointCommand`

```
int32[8] step_frequency   # Target PWM frequency (Hz); sign = direction (+fwd / -rev)
bool[8]  enable           # true = drive, false = lock/disable
```

> **Note:** The array indices map directly to `robot_joints[]` defined in `main/main.c`.

### ROS Node

The firmware registers itself as **`rassor_mcu_node`** in the default namespace.

---

## Safety

A **command watchdog** (default 1000 ms) monitors the time since the last `/joint_commands` message.
If the timeout expires (or the micro-ROS agent disconnects), `safety_stop()` is called:

- All joint target frequencies set to `0`
- All joints disabled
- `joint_task` is notified to apply the stop immediately

The watchdog resets on every received command.

---

## Components

| Component | Path | Description |
|---|---|---|
| `as5600` | `components/as5600/` | Driver for the AS5600 magnetic angle encoder (I²C) |
| `joint` | `components/joint/` | Joint abstraction: init, read position, set velocity |
| `pcf8575` | `components/pcf8575/` | Driver for the PCF8575 16-bit I/O expander (I²C) |
| `stepper_motor_encoder` | `components/stepper_motor_encoder/` | RMT-based step-pulse encoder (curve & uniform modes) |
| `tca9548a` | `components/tca9548a/` | Driver for the TCA9548A 8-channel I²C multiplexer |
| `uros_utils` | `components/uros_utils/` | ESP32 serial transport + micro-ROS logging utilities |

### `joint` API

```c
bool joint_init(robot_joint_t *joint);
bool joint_read_position(robot_joint_t *joint);   // result in current_position_rad (rad)
bool joint_set_velocity(robot_joint_t *joint, int32_t frequency_hz);
```

---

## Logging

Logging is controlled at compile time via **menuconfig** (`idf.py menuconfig` → *Micro-ROS Log*).

| Kconfig option | Default | Description |
|---|---|---|
| `CONFIG_ENABLE_MICROROS_LOGGING` | `y` | Enable `/rosout` publisher |
| `CONFIG_SAFE_LOG_LEVEL` | `INFO` (3) | Minimum compiled-in level (0 = None … 5 = Verbose) |
| `CONFIG_UROS_LOG_QUEUE_SIZE` | `20` | Async queue depth for inter-task log messages |

Two sets of macros are available:

- **`UROS_LOG{E,W,I,D}`** — synchronous, call only from `micro_ros_task`.
- **`ASYNC_SAFE_LOG{E,W,I,D}`** — enqueues to a FreeRTOS queue; safe to call from `joint_task` or ISRs.

When `CONFIG_ENABLE_MICROROS_LOGGING=n` all macros compile to no-ops (zero overhead).

---

## Dependencies

| Dependency | Version |
|---|---|
| ESP-IDF | `5.4.0` |
| `micro-ros/micro_ros_espidf_component` | `27.0.0-rolling.20260821` |

micro-ROS transport is configured as **custom UART** (`-DRMW_UXRCE_TRANSPORT=custom`), set in `app-colcon.meta`.

---

## Build & Flash

### Prerequisites

- [ESP-IDF v5.4](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32/get-started/) installed and sourced.
- A running micro-ROS agent on the host connected via UART (default `UART0`).

### Build

```bash
# 1. Source ESP-IDF
source $IDF_PATH/export.sh

# 2. Configure (optional — review defaults in sdkconfig.defaults)
idf.py menuconfig

# 3. Build
idf.py build

# 4. Flash
idf.py flash
```

### Running the micro-ROS Agent (host side)

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 115200
```

Once the agent is running and the ESP32 boots, the node will appear in the ROS 2 graph within ~1 second.

---

## Project Structure

```
firmware/
├── app-colcon.meta              # micro-ROS colcon build metadata (UART transport)
├── CMakeLists.txt               # Top-level ESP-IDF project
├── sdkconfig.defaults           # Default SDK configuration
├── dependencies.lock            # Pinned component versions
├── main/
│   ├── main.c                   # Application entry point & FreeRTOS tasks
│   ├── Kconfig.projbuild        # menuconfig options for logging
│   └── idf_component.yml        # Component Manager manifest
├── components/
│   ├── as5600/                  # AS5600 encoder driver
│   ├── joint/                   # Joint abstraction layer
│   ├── pcf8575/                 # PCF8575 I/O expander driver
│   ├── stepper_motor_encoder/   # RMT step-pulse encoder
│   ├── tca9548a/                # TCA9548A I²C mux driver
│   └── uros_utils/              # Serial transport & micro-ROS logger
└── extra_ros_packages/
    └── rassor_interfaces/       # Custom ROS 2 message definitions
        └── msg/JointCommand.msg
```
