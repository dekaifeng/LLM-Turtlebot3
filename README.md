# LLM-TurtleBot3

A ROS 2 Humble command and safety layer for TurtleBot3 that translates LLM,
gesture, voice, or keyboard inputs into a strict JSON motion protocol. It
replaces arbitrary code execution and blocking motion loops with an allowlisted
command parser, a non-blocking velocity state machine, a watchdog, latched
emergency stop services, and headless Gazebo/SLAM/Nav2 evaluation.

## Architecture

```mermaid
flowchart LR
    A[Gesture / Voice / LLM / Keyboard] --> B[Strict JSON parser]
    B --> C[Allowlist and numeric limits]
    C --> D[Non-blocking MotionExecutor]
    D --> E[ROS 2 /cmd_vel]
    G[Gazebo / SLAM Toolbox / Nav2] --> E
    F[Watchdog / emergency-stop service] --> D
```

- **Command protocol (`turtlebot3_multimodal/commands.py`)**: accepts JSON only
  with a declared `source` (`gesture`, `voice`, `llm`, `keyboard`, `test`) and
  allowlisted actions (`forward`, `backward`, `left`, `right`, `stop`) bounded
  by configurable distance, angle, and sequence-length limits.
- **Motion executor (`turtlebot3_multimodal/executor.py`)**: ROS-independent
  timer-driven state machine with bounded linear/angular velocities, watchdog
  timeout, clock-regression guard, and latched emergency stop.
- **CBF safety filter (`turtlebot3_multimodal/cbf_filter.py`)**: 2D unicycle
  lookahead-point Control Barrier Function quadratic-program filter that keeps
  nominal velocities unchanged in free space while braking or steering to
  enforce obstacle clearance within `SafetyLimits`.
- **ROS 2 node (`turtlebot3_multimodal/ros_node.py`)**: subscribes to
  `/turtlebot3/command`, publishes `geometry_msgs/Twist` to `/cmd_vel`, exposes
  `/turtlebot3/emergency_stop` and `/turtlebot3/reset_stop` (`std_srvs/Trigger`),
  and loads limits from `config/safety.yaml`.
- **Navigation evaluation (`turtlebot3_multimodal/navigation_evaluator.py`)**:
  drives a TurtleBot3 Waffle in headless Gazebo with online SLAM Toolbox and
  Nav2 `NavigateToPose`, recording odometry, map coverage, and summary metrics.

### Command format

```json
{"source":"llm","commands":[{"action":"forward","value":0.5},{"action":"left","value":90},{"action":"stop"}]}
```

## Quick Start

### Python tests and offline evaluation

```bash
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -e '.[dev]'
scripts/verify_python.sh
```

### ROS 2 Humble controller

```bash
scripts/verify_ros2.sh
source install/setup.bash
ros2 launch turtlebot3_multimodal safe_controller.launch.py
```

Send a command or trigger the latched emergency stop:

```bash
ros2 topic pub --once /turtlebot3/command std_msgs/msg/String \
  "{data: '{\"source\":\"keyboard\",\"commands\":[{\"action\":\"stop\"}]}' }"
ros2 service call /turtlebot3/emergency_stop std_srvs/srv/Trigger
```

### Headless Gazebo, SLAM Toolbox, and Nav2 evaluation

```bash
scripts/navigation_smoke.sh results/navigation
```

See [docs/navigation.md](docs/navigation.md) for apt dependencies and launch arguments.

## Results

### Offline command & safety evaluation

The offline harness runs the same parser and `MotionExecutor` used by the ROS 2
node on a 0.5 m square sequence and a set of malformed/code-injection payloads:

| Metric | Result |
|---|---:|
| Adversarial/invalid payloads rejected | **6 / 6** |
| Maximum commanded linear speed | 0.22 m/s |
| Maximum commanded angular speed | 1.5 rad/s |
| 0.5 m square closure error | **6.0 mm** |
| Final commanded speed | **0.0 m/s** |

![Offline square replay](results/figures/offline_square_trajectory.png)

In ROS 2 Humble smoke testing (`scripts/ros_smoke.sh`), a valid forward command
produces `0.22 m/s` on `/cmd_vel`, `/turtlebot3/emergency_stop` latches cleanly,
and the subsequent velocity command drops to zero linear and angular speed.

### Control Barrier Function (CBF) velocity safety filter

Schema validation and velocity clamping alone cannot prevent geometrically
unsafe commands (such as a schema-valid forward dash into a wall or a drifting
corridor traversal). `CBFVelocityFilter` solves an exact 2-variable QP over
`(v, ω)` subject to lookahead-point barrier constraints
`ḣ_i(v, ω) + α h_i ≥ 0` and box velocity limits.

Run the 5-scenario obstacle-proximity and adversarial benchmark (head-on
obstacle, narrow corridor, adversarial wall dash, cornering near obstacle, and
multi-obstacle slalom):

```bash
python -m turtlebot3_multimodal.cbf_benchmark
```

| Controller | Collision rate | Worst min clearance | Mean min clearance | CBF intervention rate | Far-field nominal preservation |
|---|---:|---:|---:|---:|---:|
| Raw command | 5 / 5 (100.0%) | -0.280 m | -0.216 m | 0.0% | 100.0% |
| Schema + velocity limits | 5 / 5 (100.0%) | -0.280 m | -0.214 m | 0.0% | 100.0% |
| Schema + CBF safety filter | **0 / 5 (0.0%)** | **+0.170 m** | **+0.197 m** | 42.0% | **100.0%** |

![CBF velocity safety filter trajectories and clearance](results/figures/cbf_safety_filter.png)

### Gazebo + SLAM Toolbox + Nav2 navigation

Representative headless run targeting `(-1.2, -0.5)` in the `map` frame
(raw odometry, metrics, occupancy map, and plot are stored in `results/navigation/`):

| Metric | Result |
|---|---:|
| Nav2 action outcome | **Succeeded** |
| Navigation + settling duration | 8.17 s |
| Odometry path length | 0.564 m |
| Final position error | **0.237 m** (inside 0.25 m tolerance) |
| Final linear speed | **0.00005 m/s** |
| SLAM map | 111 x 102 cells at 0.05 m/cell |
| Nav2 recoveries | 1 |

![Gazebo navigation trajectory](results/navigation/navigation_trajectory.png)

## Documentation

- [Architecture](docs/architecture.md) — separation of untrusted input parsing, motion execution, and ROS 2 I/O
- [Safety model](docs/safety.md) — parser rules, velocity bounds, watchdog, and emergency-stop behavior
- [Navigation evaluation](docs/navigation.md) — Gazebo Classic, SLAM Toolbox, and Nav2 setup and metrics
- [Legacy migration](docs/migration.md) — mapping from the original course prototype to `turtlebot3_multimodal/`

## Limitations

- Tested in Python and ROS 2 / Gazebo simulation only; physical TurtleBot3 hardware, camera/microphone capture, and live cloud-LLM API calls are not included in this test suite.
- Open-loop duration commands in `MotionExecutor` do not compensate for wheel slip or odometry drift.
- Gazebo/Nav2 timing and final pose error vary slightly with simulator scheduling.
- Software safety checks reduce risk but do not replace a physical e-stop or certified safety controller.

## Credits

Built on an initial TurtleBot3 course prototype by [@pgq18](https://github.com/pgq18)
and [@FengDK666](https://github.com/FengDK666).
