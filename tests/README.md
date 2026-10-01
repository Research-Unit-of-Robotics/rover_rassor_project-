# RASSOR Joint Command Test Suite

A collection of standalone ROS 2 Python scripts for validating joint command
execution on the RASSOR rover firmware over Micro-ROS.

All scripts publish to `/joint_commands` (`rassor_interfaces/msg/JointCommands`)
and subscribe to `/joint_states` (`sensor_msgs/msg/JointState`) for encoder
feedback.  The firmware's joint slot mapping is:

| Index | Name           |
|-------|----------------|
| 0     | FR\_WHEEL      |
| 1     | FL\_WHEEL      |
| 2     | RR\_WHEEL      |
| 3     | RL\_WHEEL      |
| 4     | Front Shoulder |
| 5     | Rear Shoulder  |
| 6     | Front Drum     |
| 7     | Rear Drum      |

---

## Prerequisites

```bash
# Source the workspace (adjust path as needed)
source ~/rover_rassor_project-/onboard_ws/install/setup.bash

# Make sure the Micro-ROS agent is running
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

---

## Test Scripts

### 1. `test_erratic_commands.py` — Random erratic joystick-like commands
Simulates an operator wildly wiggling a joystick. Uses a sinusoidal drift +
random noise model to generate bursty, irregular commands to all enabled joints.

```bash
python3 tests/test_erratic_commands.py
```

### 2. `test_single_command.py` — Single command, wait for completion
Publishes one `JointCommand` for a specific joint and then watches `/joint_states`
until the joint comes to rest (position stops changing), reporting elapsed time.

```bash
python3 tests/test_single_command.py --joint 0 --freq 800 --steps 2000
```

Options:
- `--joint`   Joint index (default: 0)
- `--freq`    Step frequency in Hz, sign = direction (default: 800)
- `--steps`   Number of steps (default: 2000)
- `--timeout` Max seconds to wait for completion (default: 30)

### 3. `test_interrupt_direction.py` — Direction interrupt / deceleration test
Sends a forward command and after a short delay sends the opposite-direction
command. Logs position samples so you can verify the firmware decelerates before
reversing instead of hard-stopping.

```bash
python3 tests/test_interrupt_direction.py --joint 0 --freq 1300 --steps 5000 --delay 0.3
```

Options:
- `--joint`  Joint index (default: 0)
- `--freq`   Initial step frequency (default: 1300)
- `--steps`  Steps for both commands (default: 5000)
- `--delay`  Seconds before sending the opposite command (default: 0.3)

### 4. `test_synchronized_stop.py` — Multiple joints at different speeds, same stop time
Computes per-joint step frequencies so that all joints travel their assigned
step counts in the same wall-clock time, then publishes them and monitors
`/joint_states` to verify they finish simultaneously.

```bash
python3 tests/test_synchronized_stop.py
```

Edit `JOINT_GOALS` inside the script to tune which joints and how many steps each
should travel.

### 5. `test_encoder_validation.py` — Command execution validated against encoder reads
Sends a step command to a joint, samples `/joint_states` throughout execution,
and at the end computes the expected angular displacement
(`steps / steps_per_rev × 2π × gear_ratio`) and compares it against the
measured displacement from the encoder.

```bash
python3 tests/test_encoder_validation.py --joint 0 --freq 600 --steps 1000
```

Options:
- `--joint`         Joint index (default: 0)
- `--freq`          Step frequency (default: 600)
- `--steps`         Steps to execute (default: 1000)
- `--steps-per-rev` Steps per motor revolution (default: 200)
- `--gear-ratio`    Planetary gearbox ratio (default: 16.0)
- `--timeout`       Max wait time in seconds (default: 30)

---

## Running All Tests Sequentially

```bash
cd ~/rover_rassor_project-
source onboard_ws/install/setup.bash
for t in tests/test_*.py; do
    echo "=== Running $t ==="
    python3 "$t"
    sleep 2
done
```
