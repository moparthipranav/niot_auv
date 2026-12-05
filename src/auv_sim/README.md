# Mission planner simulation and command checks

This guide covers the Gazebo buoy mission simulation and how to follow a
command from the mission planner through the reactive control layer. The
simulation launch starts Gazebo, bridges the AUV velocity command, starts the
buoy detector and mission node, and starts the reactive controller. It also
publishes the mission task, target color, control enable, and selected source.

## Build

From the workspace root:

```bash
cd /home/faculty/niot_auv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to auv_sim auv_mission_planner test_mission
source install/setup.bash
```

Source the ROS and workspace setup files in every terminal used below.

## Launch the simulation

In Terminal 1:

```bash
cd /home/faculty/niot_auv
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch auv_sim sim.launch.py target_color:=green
```

The launch defaults to `active_task:=buoy`, `select_source:=buoy`, and
`fake_sensors:=false`. The launch publishes the mission trigger topics itself;
no separate mission-start command is needed. The simulated detector publishes
vision detections from the Gazebo camera.

## Torpedo heart-cutout test

Build and source the workspace, then run the torpedo-specific Gazebo test:

```bash
colcon build --symlink-install --packages-up-to auv_sim auv_mission_planner
source install/setup.bash
ros2 launch auv_sim torpedo_heart_test.launch.py
```

The AUV starts 0.65 m to the side of the cutout centerline and faces away from
the target, so the camera initially cannot see it. The behavior tree responds
with its in-place yaw sweep (`0.25 rad/s`); it should acquire the cutout when
the camera turns toward it. The sweep has a 25-second timeout before it
reports failure and retries.

The Gazebo front-camera sensor publishes rendered images, which
`ros_gz_bridge` forwards to `/camera/image_raw`. The `auv_vision`
`torpedo_detection` node detects the red panel and publishes the measured
target center and estimated range; no vision pose is injected. The torpedo is
positioned relative to the AUV and held by Gazebo's detachable-joint system.
The fire trigger detaches and launches it through the heart aperture. This
exercises the simulated camera, classical CV pipeline, and projectile mount,
but not a physical camera, YOLO detector, or Pi launcher hardware.

The simulation runs without a hardware serial connection. For the real AUV,
calibrate `target_width_m` and `horizontal_fov` to the cutout and camera before
relying on the estimated range.

## Bin-drop simulation with the setpoint architecture

Build and run the bin-drop task using the behavior-tree planner, guidance
action server, setpoint controller, and payload action server:

```bash
colcon build --symlink-install --packages-up-to auv_sim
source install/setup.bash
ros2 launch auv_sim bin_drop_new_architecture.launch.py
```

To open the Gazebo graphical interface, use:

```bash
ros2 launch auv_sim bin_drop_new_architecture.launch.py gui:=true
```

This launch does not start the legacy reactive controller, dropper mission
node, or bin detector. The new `bin_drop_target_detector` publishes the
Gazebo camera's marked-bin detections as the new target-detection message.
`bin_drop_sim_adapter` is simulation-only: it converts the setpoint
controller's thruster outputs into Gazebo velocity commands and maps the new
payload action to Gazebo's detachable-joint trigger. Hardware PWM is disabled.
The default allocation has no lateral thruster authority, so the adapter
doesn't command lateral translation. In this fixed-world task, waypoint
transit centers the AUV over the bin, so visual servoing is disabled; the
detected-bin check still gates payload release.

## Full competition course with the setpoint architecture

The full course follows the supplied pool layout (20 m wide by 25 m long),
with boundary walls, a marked start, a connected eight-segment orange route,
red/green/yellow buoys, an L-gate, separate O- and X-marked bins, a
heart-aperture torpedo target in a different lane from the X bin, and two
octagon exit markers. The AUV starts at `(-11.1, 0, 2)` facing along +X.
Mission legs follow the orange route to each task approach, including the
final exit leg. Its mounted torpedo sits below and behind the front-camera
view so it does not appear as a rod across the image. The mission runs
orange-path following, buoy approach, L-gate passage, X-bin marker drop,
torpedo firing, and surfacing at the right octagon in that order. The launch
uses the behavior-tree planner, guidance action server, setpoint controller,
payload action server, new image detectors, and simulation-only Gazebo
adapters. It does not start the legacy mission sequencer, reactive controller,
or legacy perception nodes.

Build and launch the visible Gazebo simulation:

```bash
colcon build --symlink-install --packages-up-to auv_sim
source install/setup.bash
ros2 launch auv_sim competition_mission_new_architecture.launch.py
```

For a headless run, use `gui:=false`. Mission progress is published as JSON
on `/mission/status`; payload actions appear on `/m64/command`. The marker
detaches into the bin, and the simulated torpedo is detached and propelled
through the heart target. An objective failure aborts the remaining sequence
and invokes the safety-surface behavior rather than silently skipping the
failed task.

Inspect the trigger and selected commands with:

```bash
ros2 topic echo /actuators/torpedo_fire
ros2 topic echo /control/selected_command_vel
ros2 topic echo /control/status
ros2 topic echo /vision/torpedo_pose
ros2 topic hz /camera/image_raw
ros2 topic echo /torpedo/detach
```

View the annotated camera frames on `/vision/torpedo/debug_image`.

## Follow the command flow

Open a separately sourced terminal for each check. These topics show the
command flow at its stages:

1. **Mission planner request to the controller:**

   ```bash
   ros2 topic echo /control/requests/buoy
   ```

2. **Command selected by the reactive controller:**

   ```bash
   ros2 topic echo /control/selected_command_vel
   ```

3. **Controller state and selected source:**

   ```bash
   ros2 topic echo /control/status
   ```

4. **Velocity command bridged to Gazebo:**

   ```bash
   ros2 topic echo /model/auv/cmd_vel
   ```

The control layer publishes a `geometry_msgs/msg/Twist` (surge, sway, heave,
roll, pitch, and yaw). The selected command is also encoded and sent over the
controller's serial connection when available. In this simulation launch,
`/control/selected_cmd_vel` is remapped to `/model/auv/cmd_vel`; use
`/control/selected_command_vel` to inspect the selected Twist under its
unremapped topic name.

To confirm which topics are available:

```bash
ros2 topic list
ros2 topic info /control/requests/buoy
ros2 topic info /control/selected_command_vel
ros2 topic info /model/auv/cmd_vel
```

## Inspect estimated thruster outputs

In another sourced terminal, run the command monitor:

```bash
ros2 run test_mission thruster_cmd_monitor --ros-args \
  -p command_topic:=/control/selected_command_vel
```

The monitor prints the mixed normalized value and a corresponding PWM
**estimate** for each configured thruster. It uses an example six-thruster
mixer; the repository does not establish that this matrix matches the
simulated or physical vehicle. These readings are not Gazebo motor outputs or
proof of actual ESC PWM. Confirm the vehicle's allocation matrix before using
the estimates as vehicle-specific values.

## Safety and scope

The reactive controller attempts to open `/dev/ttyTHS1` by default and sends
serial command frames if the port is available. The simulation launch does
not override that setting. Do not run it on a machine connected to an
actuated vehicle unless the serial path and thrusters have been made safe.

This is the `auv_sim` buoy mission launch. The separate `test_mission_sim`
package runs a standalone time-based mission simulation; it does not exercise
the mission-planner-to-reactive-controller command path described here.
