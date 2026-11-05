# Standalone time-based AUV test mission

This package is independent of `auv_mission_planner` and has no navigation,
DVL/IMU, vision, or simulation imports. The executor publishes normalized
`geometry_msgs/Twist` requests and uses elapsed monotonic time only.

## Repository interface assumptions

The current workspace does **not** expose `/cmd_vel` as its vehicle command
input. Its reactive control layer accepts manual commands on
`/control/request`, accepts source selection on `/control/select_source`, and
accepts enable state on `/control/enable`. Selected commands are observable on
`/control/selected_cmd_vel`; the control layer sends them to the Raspberry Pi
over its existing serial connection. Depth is published as `std_msgs/Float32`
on `/sensors/depth`.

The real-vehicle launch starts only this mission node. On an accepted `~/start`
service call, when `dry_run:=false`, it selects the existing `manual` source and
enables the existing control layer. On completion, abort completion, or node
shutdown it sends neutral commands and disables that layer. In dry-run mode it
does not enable the vehicle and publishes only to `/cmd_vel_dry`.

This workspace's control layer documents a Jetson-to-Pi UART ESC command path;
it does not document direct Pi GPIO PWM output. The command monitor therefore
reports a PWM **estimate**, not proof of actual PWM at an ESC.

## Build on ROS 2 Jazzy / Ubuntu 24.04

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to test_mission test_mission_sim
source install/setup.bash
```

`test_mission` only needs ROS messages/services already used by the workspace.
The simulation tools additionally use PyYAML and matplotlib; these are
available as `python3-yaml` and `python3-matplotlib` on Ubuntu.

## Dry-run on the vehicle

Start the sequencer in safe mode (the launch default) and monitor its diagnostic
stream in a second sourced terminal:

```bash
ros2 launch test_mission mission_real.launch.py
ros2 run test_mission thruster_cmd_monitor --ros-args \
  --params-file /path/to/niot_auv/install/test_mission/share/test_mission/config/mission.yaml \
  -p command_topic:=/cmd_vel_dry
```

Trigger only after checking the planned timeline and securing the vehicle:

```bash
ros2 service call /mission_sequencer_node/start std_srvs/srv/Trigger "{}"
```

In dry-run mode no commands are sent to `/control/request` and the controller
is not enabled. The monitor prints each mixed normalized thruster value and its
estimated PWM, and flags non-finite/out-of-range values and a command rate
below 10 Hz. The monitor defaults to `/control/selected_cmd_vel` for observing
the existing downstream control path; it can instead observe `/cmd_vel_dry`
as above.

## Real-vehicle launch

The real launch intentionally starts only `mission_sequencer_node`; bring up
the existing reactive control layer separately. Keep the vehicle physically
safe, and switch off dry-run only after confirming the topic and controller
setup:

```bash
ros2 launch test_mission mission_real.launch.py dry_run:=false
ros2 run test_mission thruster_cmd_monitor
ros2 service call /mission_sequencer_node/start std_srvs/srv/Trigger "{}"
```

When started in real mode, the sequencer selects `manual` and enables
`/control/enable`; it does not start or depend on any mission-planner node.
`/sensors/depth` is used only for the configured `max_depth_m` abort limit.
The final mission command is neutral and the controller is disabled.

An abort can be requested while running with:

```bash
ros2 service call /mission_sequencer_node/abort std_srvs/srv/Trigger "{}"
```

With `abort_surfaces:=true`, it first sends neutral and then performs a
time-based ascent based on the latest depth (or `surface_distance_m` if depth
has not been received). Set `abort_surfaces:=false` to stop without surfacing.
Ctrl+C and node destruction publish five neutral commands before exit.

## Parameters and mission data

All executor tunables are ROS parameters. The installed default parameter file
is `config/mission.yaml`. The `steps_json` parameter is a JSON list encoded as a
string so ROS parameter-file type rules still permit the mission to be edited
as data. Each entry has a name, type, command vector in
`[surge, sway, heave, yaw]` order, and either a `distance_m`, `angle_deg`,
`duration_s`, or a combination. A positive `duration_s` takes precedence;
otherwise distance or angle is divided by its calibration rate. `scale` may
refer to `surge_cmd`, `heave_cmd`, or `yaw_cmd`.

Important parameters:

| Parameter | Default | Meaning |
|---|---:|---|
| `command_topic` | `/control/request` | Existing control-layer manual Twist input |
| `depth_topic` | `/sensors/depth` | Existing depth telemetry; safety only |
| `dry_run_topic` | `/cmd_vel_dry` | Diagnostic-only command stream |
| `dry_run` | `true` | Safe default; does not enable vehicle control |
| `surge_speed_mps` | `0.15` | Conservative starting speed at `surge_cmd` |
| `heave_speed_mps` | `0.05` | Conservative starting vertical speed at `heave_cmd` |
| `yaw_rate_dps` | `4.5` | Conservative starting yaw rate at `yaw_cmd` |
| `surge_cmd`, `heave_cmd`, `yaw_cmd` | `0.2`, `0.2`, `0.2` | Conservative normalized command magnitudes |
| `start_delay_s` | `5.0` | Neutral wait after start service |
| `settle_s` | `1.0` | Neutral settle between adjacent steps |
| `slew_rate_per_s` | `1.0` | Per-axis normalized command slew limit |
| `max_depth_m` | `1.5` | Abort threshold if depth messages arrive |
| `max_total_runtime_s` | `240.0` | Runtime abort limit, excluding start delay |
| `abort_surfaces` | `true` | Ascend after abort instead of stopping |
| `rate_hz` | `20.0` | Twist command and status publication rate |
| `time_scale` | `1.0` | Scales timer-based durations; use only for simulation |

The default mission has nine active operations. Each operation commands for
20 seconds; each of the eight transitions then has a separate 1-second neutral
settle. `start_delay_s` is also neutral time and does not count as an operation.
The calibration values below are conservative starting estimates, not measured
limits for your real vehicle:

| Step | Command | Duration |
|---|---|---:|
| Dive toward 1 m | heave `-0.2` | 20 s |
| Forward 1 | surge `+0.2` | 20 s |
| Turn right | yaw `-0.2` | 20 s |
| Forward 2 | surge `+0.2` | 20 s |
| Turn right | yaw `-0.2` | 20 s |
| Forward 3 | surge `+0.2` | 20 s |
| Turn left | yaw `+0.2` | 20 s |
| Forward 4 | surge `+0.2` | 20 s |
| Surface | heave `+0.2` | 20 s |

With the initial calibration, the simulator expects about 3 m per forward
operation and approximately 90 degrees per turn. Fixed 20-second durations
take precedence over the distance/angle metadata; adjust the speed calibration
to match observed real-vehicle motion. These normalized outputs are not a
hardware current limiter: check actual ESC/PWM scaling, controller limits, and
measured motor current before enabling the real vehicle.

## Thruster mixer assumptions

The repository does not contain a thruster-allocation matrix for this test
vehicle. The monitor provides an explicit, configurable **example** matrix for
four diagonal horizontal thrusters and two vertical thrusters. Its rows map
`[surge, sway, heave, yaw]` to `[front_left, front_right, rear_left,
rear_right, vertical_front, vertical_rear]`:

```text
[ 1,  1, 0, -1]
[ 1, -1, 0,  1]
[ 1, -1, 0, -1]
[ 1,  1, 0,  1]
[ 0,  0, 1,  0]
[ 0,  0, 1,  0]
```

This matrix is not vehicle-certified. Confirm each motor's physical direction
and replace the `mixing_matrix` and `thruster_names` parameters with the actual
allocation before treating the PWM estimates as vehicle-specific. The
monitor flags mixed values outside `[-1, 1]`, then clamps only the displayed
PWM estimate to 1100–1900 µs (1500 µs neutral).

## Pool calibration

1. With the vehicle restrained and props clear of people, command surge at the
   configured `surge_cmd` for a measured interval. Measure displacement and set
   `surge_speed_mps = distance_m / elapsed_s`.
2. Measure yaw over a timed yaw pulse and set
   `yaw_rate_dps = absolute_heading_change_deg / elapsed_s`.
3. Measure heave rate similarly, then set `heave_speed_mps` to
   `absolute_depth_change_m / elapsed_s`.
4. Repeat in both directions. The configured per-operation durations remain
   20 seconds; tune calibrated speeds and command magnitudes to get conservative
   distances and angles over that interval. Stop and retune if measured motion
   or current is higher than expected.
5. Change values in `config/mission.yaml`, rebuild/source if needed, and repeat
   the dry-run/simulation before a tethered pool test.

## Standalone simulation

The separate `test_mission_sim` package has a 50 Hz kinematic vehicle, a
trajectory checker, and an RViz-independent command-line simulation:

```bash
python3 src/test_mission_sim/run_sim_test.py
```

It uses the mission configuration and calibration constants, completes without
ROS or RViz, prints PASS/FAIL measurements, and saves
`mission_sim_results.png` in the current directory. Failure scenarios can be
run explicitly:

```bash
python3 src/test_mission_sim/run_sim_test.py --scenario depth_limit
python3 src/test_mission_sim/run_sim_test.py --scenario abort_mid_step
```

A typical default-calibration run reports approximately:

```text
Scenario: success; simulated mission time: 193.00s
Maximum depth: 1.00m
Forward legs: {"forward_1": 3.00, "forward_2": 3.00,
               "forward_3": 3.00, "forward_4": 3.00}
Turn headings: [-90.0, -180.0, -90.0]
Final depth: 0.00m
PASS
```

For ROS 2, the launch file starts the simulator, the standalone sequencer, and
the checker; the checker automatically calls the `~/start` service:

```bash
ros2 launch test_mission_sim mission_sim.launch.py
```

The launch defaults to `time_scale:=1.0` so each active operation takes 20
seconds in wall time. Do not increase it for real-vehicle operation. The
simulator publishes `/sim/pose`, `/depth`, and `/sim/path`.
These are simulation-only. Its `/cmd_vel` command topic is also simulation-only;
the real sequencer stays configured for the workspace's `/control/request`.
The checker saves top-down, depth, and surge/heave/yaw plots and exits nonzero
on a failed assertion.

## Gazebo Harmonic simulation

The Gazebo launch opens a dedicated 16 m × 16 m pool world containing a visible
AUV hull and thruster markers. It launches Gazebo Sim, the ROS-Gazebo Twist
bridge, a velocity adapter, the mission sequencer, and the trajectory checker.
The checker calls the start service automatically; no real control-layer node
is started or enabled.

Install the Jazzy Gazebo integration if it is not already present:

```bash
sudo apt install ros-jazzy-ros-gz
```

Build both packages and launch:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to test_mission test_mission_sim
source install/setup.bash
ros2 launch test_mission_sim mission_gazebo.launch.py
```

The default `time_scale:=1.0` keeps operation durations at 20 seconds. Use
`gui:=false` for a headless Gazebo server. The checker prints PASS/FAIL
measurements and saves `mission_gazebo_results.png` in its launch working
directory. Stop Gazebo with Ctrl+C after the checker finishes.

The mission publishes normalized body-frame commands in `[surge, sway, heave,
yaw]` order. The `gazebo_command_adapter` converts them to calibrated SI
velocities and applies `time_scale`. Gazebo's `VelocityControl` consumes the
linear command in the model frame, so surge stays on `linear.x` and does not
become sway as the AUV turns. ROS heave-positive-up maps to Gazebo +Z. The
world's `PosePublisher` supplies the actual Gazebo model pose; the adapter
publishes that as `/gazebo/pose` and `/gazebo/depth`. The checker and mission
depth limit use those Gazebo measurements, not the separate kinematic
simulator's `/sim/pose` or `/depth`.

This is a kinematic visualization, not a hydrodynamic or thruster-physics
simulation: the model has no buoyancy, drag, propeller response, or sensor
noise by default. It checks mission timing, path, heading, depth, and command
handling; it does not certify the PWM mixer or pool calibration.

## Tests

With the workspace sourced:

```bash
python3 -m pytest src/test_mission/test src/test_mission_sim/test
```

The pure mission duration/step tests and complete simulator checks need no ROS.
ROS service/shutdown tests are skipped when `rclpy` is not installed and run
when invoked in a ROS environment. The test cases cover duration overrides,
the default mission ordering, a complete pass, depth-limit abort/surface,
mid-step abort, and neutral commands on node shutdown.

## Pre-water checklist

1. **Thrusters disconnected:** run dry-run, inspect every command and estimated
   motor PWM, confirm command rate stays above 10 Hz, and exercise abort.
2. **Bench with props removed:** verify the actual source selection, neutral
   PWM, motor identity/direction, mixer signs, slew behavior, and emergency
   stop. Keep the vehicle secured.
3. **Tethered pool test:** start with conservative commands and a short tether,
   verify depth limit and abort-surface behavior, then retune speed
   calibrations from measured motion before trying the full path.

## Package files

```text
test_mission/
  config/mission.yaml
  launch/mission_real.launch.py
  resource/test_mission
  test_mission/__init__.py
  test_mission/mission_model.py
  test_mission/mission_sequencer_node.py
  test_mission/thruster_cmd_monitor.py
  test/test_mission_model.py
  test/test_mission_ros.py
  package.xml
  setup.cfg
  setup.py
test_mission_sim/
  worlds/test_mission_pool.sdf
  launch/mission_sim.launch.py
  launch/mission_gazebo.launch.py
  resource/test_mission_sim
  test_mission_sim/__init__.py
  test_mission_sim/vehicle_model.py
  test_mission_sim/gazebo_command_adapter.py
  test_mission_sim/sim_vehicle_node.py
  test_mission_sim/mission_checker.py
  test_mission_sim/mission_analysis.py
  test_mission_sim/run_sim_test.py
  run_sim_test.py
  test/test_simulation.py
  package.xml
  setup.cfg
  setup.py
```
