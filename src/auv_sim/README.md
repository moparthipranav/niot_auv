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
