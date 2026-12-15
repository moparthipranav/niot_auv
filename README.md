# NIOT AUV ROS 2 Workspace

This repository contains the ROS 2 software for the NIOT AUV mission, vision,
control, and simulation workflows. Mission and perception nodes publish
`geometry_msgs/msg/Twist` requests. The legacy reactive-control path sends its
own compact binary UART frames; the setpoint-based Pi 4 path exchanges
newline-delimited JSON with `pi4_control_daemon.py` through
`jetson_pi_bridge`. Simulation launches bridge selected commands to Gazebo
instead.

The Pi 4 mission-control path (`jetson_pi_bridge` and `pi4_control_daemon.py`)
and the alternate Pi 5 sensor/I/O path communicate with the Mission Jetson over
UART using newline-delimited JSON. Defaults are `/dev/ttyTHS1` on Jetson and
`/dev/serial0` on the Pi, both at 460800 baud; all are configurable in the
launch arguments or daemon CLI. Connect TX-to-RX in both directions and share
ground. Use 3.3 V TTL UART (not RS-232 or 5 V), enable the Pi UART, and disable
its serial console. Do not run another process such as
`reactive_control_layer` on the same Jetson UART at the same time.
The reactive controller's binary frame protocol is not compatible with the
JSON protocol used by the Pi 4/Pi 5 I/O daemons; run only one controller path.

## Packages

| Package | Purpose |
|---|---|
| `auv_interfaces` | Custom messages, including `BinDetection`. |
| `auv_vision` | Camera input, object detection, and bin/marker detection. |
| `auv_mission_planner` | Mission sequencer and buoy, gate, path, dropper, torpedo, and reactive-control nodes. |
| `auv_sim` | Gazebo worlds and integrated buoy/dropper mission simulations. |
| `test_mission` | Independent, configurable time-based mission sequencer and thruster-command monitor. |
| `test_mission_sim` | Kinematic and Gazebo simulations/checkers for `test_mission`; these do not run the mission-planner control path. |

## Prerequisites and build

The documented ROS build environment is ROS 2 Jazzy on Ubuntu 24.04. Install
the ROS packages required by the launch path you intend to use. For Gazebo
Harmonic integration, install `ros-jazzy-ros-gz`. `test_mission_sim` also uses
PyYAML and matplotlib. Vision nodes use OpenCV through `cv_bridge`; the
YOLO deployment additionally uses a separate inference container.

Build all workspace packages from the repository root:

```bash
cd /home/faculty/niot_auv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

In every new terminal, source both environments before running ROS commands:

```bash
cd /home/faculty/niot_auv
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

To build only packages for a particular workflow, use
`colcon build --symlink-install --packages-up-to <package...>`.

## Test the workspace

Run package tests with ROS sourced:

```bash
colcon test --event-handlers console_direct
colcon test-result --verbose
```

Run the standalone mission/simulator Python tests directly:

```bash
python3 -m pytest src/test_mission/test src/test_mission_sim/test
```

Run the command-line mission simulation without ROS or RViz:

```bash
python3 src/test_mission_sim/run_sim_test.py
python3 src/test_mission_sim/run_sim_test.py --scenario depth_limit
python3 src/test_mission_sim/run_sim_test.py --scenario abort_mid_step
```

## Integrated mission-planner Gazebo simulation

The `auv_sim` buoy launch starts Gazebo, the ROS-Gazebo bridge, the simulated
buoy detector, `buoy_mission_node`, and `reactive_control_layer`. It also
publishes the buoy task, target color, control-enable, and source-selection
topics; no separate mission-start command is needed. The default task and
selected source are both `buoy`.

In Terminal 1:

```bash
ros2 launch auv_sim sim.launch.py target_color:=green
```

In separate sourced terminals, inspect each stage of the command path:

```bash
# Mission behavior's request to the reactive controller
ros2 topic echo /control/requests/buoy
```

```bash
# Command selected by the reactive controller
ros2 topic echo /control/selected_command_vel
```

```bash
# Enabled state and selected source
ros2 topic echo /control/status
```

```bash
# Velocity command bridged to Gazebo
ros2 topic echo /model/auv/cmd_vel
```

The control layer's `/control/selected_cmd_vel` topic is remapped to
`/model/auv/cmd_vel` by this launch. `/control/selected_command_vel` is the
unremapped selected `Twist` for observation. Check discovery and message
connections with:

```bash
ros2 topic list
ros2 topic info /control/requests/buoy
ros2 topic info /control/selected_command_vel
ros2 topic info /model/auv/cmd_vel
```

For estimated per-thruster outputs, run in another sourced terminal:

```bash
ros2 run test_mission thruster_cmd_monitor --ros-args \
  -p command_topic:=/control/selected_command_vel
```

The monitor's default mixer is an example allocation and its PWM values are
estimates, not actual Gazebo motor outputs or measured ESC PWM. Confirm the
vehicle's thruster allocation and signs before relying on those estimates.

**Hardware safety:** whenever the reactive controller is started, it attempts
to open `/dev/ttyTHS1` by default and sends serial frames if available. The
simulation launches do not disable this path. Do not run them on a machine
connected to an actuated vehicle unless the serial path and thrusters have
been made safe.

## Dropper Gazebo simulation

`auv_sim` also has a bin-drop test world. The legacy `dropper_test.launch.py`
uses the reactive controller and legacy dropper mission. To run the task with
the newer setpoint-based architecture and without those legacy nodes, use:

```bash
ros2 launch auv_sim bin_drop_new_architecture.launch.py
```

This runs the behavior-tree planner, guidance server, `auv_control` setpoint
controller, payload action server, and a simulation-only adapter for Gazebo's
velocity and detachable-joint interfaces. It also uses the new simulation
bin-target detector. Hardware PWM is disabled. See `src/auv_sim/README.md`
for details.

The legacy launch remains available as:

```bash
ros2 launch auv_sim dropper_test.launch.py
```

## Full competition-course Gazebo simulation

The new-architecture course models the 20 m by 25 m pool, starts the AUV at
`(-11.1, 0, 2)`. Its connected orange route bends through the course between
the buoy, L-gate, X bin, torpedo target, and right-octagon exit; the X bin and
torpedo are in separate lateral lanes, with the O-marked bin modeled as a
second course fixture. Each mission leg follows the orange path to its task
approach. The mission uses the new setpoint architecture without the legacy
sequencer, reactive controller, or perception nodes:

```bash
colcon build --symlink-install --packages-up-to auv_sim
source install/setup.bash
ros2 launch auv_sim competition_mission_new_architecture.launch.py
```

Use `gui:=false` for a headless run. Progress is published on
`/mission/status`; payload actuator requests are published on
`/m64/command`. Failed required objectives stop the sequence and trigger the
safety-surface behavior.

Useful observation commands in separate terminals:

```bash
ros2 topic echo /vision/bin_detection
ros2 topic echo /control/requests/dropper
ros2 topic echo /control/selected_command_vel
ros2 topic echo /control/status
```

Set `visualize:=false` to disable the debug image viewer. See
[src/auv_sim/README.md](src/auv_sim/README.md) for the buoy command-tracing
walkthrough and [docker/yolo/README.md](docker/yolo/README.md) for vision and
dropper details.

## Vision and mission-planner nodes

For a camera/model-driven buoy mission, the ROS nodes run in separate sourced
terminals. The YOLO inference server is separate; its Docker setup and the
detector's TCP connection are documented in
[docker/yolo/README.md](docker/yolo/README.md).

```bash
ros2 run auv_vision camera_publisher
```

```bash
ros2 run auv_vision object_detector --ros-args \
  -p inference_host:=127.0.0.1 -p inference_port:=8765
```

```bash
ros2 run auv_mission_planner reactive_control_layer
```

```bash
ros2 run auv_mission_planner mission_task_node --ros-args \
  -p target_buoy_color:=red
```

```bash
ros2 run auv_mission_planner mission_sequencer_node
```

The sequencer coordinates tasks and control selection; the buoy node publishes
its request on `/control/requests/buoy`. To begin a mission, first verify the
controller and command topics and ensure the vehicle is secured, then publish
the start signal:

```bash
ros2 topic pub --once /mission/start std_msgs/msg/Bool "{data: true}"
```

Observe perception and control requests with:

```bash
ros2 topic echo /vision/detections
ros2 topic echo /control/requests/buoy
ros2 topic echo /control/selected_command_vel
ros2 topic echo /control/status
```

The mission planner also provides `path_mission_node`, `gate_mission_node`,
`dropper_mission_node`, and `torpedo_mission_node`. These consume their
corresponding task/perception topics and publish requests on
`/control/requests/path`, `/control/requests/gate`,
`/control/requests/dropper`, and `/control/requests/torpedo`.

## Standalone time-based mission

`test_mission` is separate from the behavior-tree mission planner. It defaults
to safe dry-run mode, publishing diagnostic commands to `/cmd_vel_dry` without
enabling the reactive controller.

Start the sequencer in Terminal 1:

```bash
ros2 launch test_mission mission_real.launch.py
```

In Terminal 2, monitor its dry-run stream. The installed parameter file defines
the example thruster mixer:

```bash
ros2 run test_mission thruster_cmd_monitor --ros-args \
  --params-file install/test_mission/share/test_mission/config/mission.yaml \
  -p command_topic:=/cmd_vel_dry
```

After reviewing the mission and securing the vehicle, start it:

```bash
ros2 service call /mission_sequencer_node/start std_srvs/srv/Trigger "{}"
```

The default mission contains timed dive, forward, turn, and surface steps; its
parameters and sequence are in `src/test_mission/config/mission.yaml`. The
standalone sequencer's real-control workflow, parameter descriptions, and
thruster-mixer assumptions are documented in
[src/test_mission/README.md](src/test_mission/README.md). Request an abort with:

```bash
ros2 service call /mission_sequencer_node/abort std_srvs/srv/Trigger "{}"
```

### Standalone ROS simulations

These simulations exercise `test_mission`, not the mission-planner/reactive
control path described above.

Kinematic simulator and checker:

```bash
ros2 launch test_mission_sim mission_sim.launch.py
```

Gazebo Harmonic simulator, command adapter, and checker:

```bash
ros2 launch test_mission_sim mission_gazebo.launch.py
```

For a headless Gazebo run or faster simulated timing, use launch arguments,
for example:

```bash
ros2 launch test_mission_sim mission_gazebo.launch.py gui:=false time_scale:=1.0
```

The standalone Gazebo simulation is a kinematic visualization, not a
hydrodynamic or thruster-physics model. It checks mission timing, path, heading,
depth, and command handling; it does not certify the PWM mixer or hardware.

## Real-hardware reminder

The safe starting point is dry-run. Hardware operation is a separate workflow:
confirm the UART configuration, control-layer source selection, thruster
allocation, neutral behavior, command rate, depth safety settings, and abort
behavior with the vehicle secured and props removed before any in-water use.
The estimated PWM monitor is not a substitute for validating the actual ESC
and motor outputs.
