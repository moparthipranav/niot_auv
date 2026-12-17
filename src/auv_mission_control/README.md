# Mission control UI

A web page for configuring, launching, watching and reviewing AUV runs. It runs on the
**mission Jetson**. You open it in a browser on the laptop, and nothing needs installing
there. The page uses no internet resources, so it works at a pool with no internet.

The mission does not depend on the laptop. The start countdown, the mission, the recording
and the automatic stop all run on the Jetson. When the AUV dives and the Wi-Fi drops,
nothing stops. Reconnect after it surfaces and open **Results**.

## Start it

On the mission Jetson, from the repository folder:

```bash
sudo ./start-mission-ui.sh        # starts the container in the background if needed
```

It prints the addresses to open, for example `http://10.36.144.20:8080`. Use the Jetson's
Wi-Fi or Ethernet address, whichever the laptop is connected to. Stop it with
`sudo ./start-mission-ui.sh --stop`. Stopping it also stops any nodes it launched.

Build it once, inside the container, together with the rest:
`cd /ws && colcon build && source install/setup.bash`.

> Start the UI with this script, not from a `sudo ./start-auv.sh` terminal. Leaving
> that terminal's shell stops the container, and with it the UI and any mission. After the
> script has started the container, `start-auv.sh` opens extra shells safely.

The Raspberry Pi daemon is not started by the UI. Start `pi4_control_daemon.py` on the Pi
as usual; the **Pi telemetry** check turns green once it talks over the UART.

## Using it

1. **Setup**: the objectives in order, with switches to leave some out of a run, a
   *Place* button to set a waypoint by clicking the pool map, and every mission, arena,
   octagon and guidance setting. **Raw YAML** covers anything the forms do not show.
   **Checks** lists errors, which block the launch (for example a waypoint outside the
   arena or deeper than the safe depth), and warnings. Save the settings as a
   **profile**; unsaved edits are also kept in the browser. Under *Mission & arena*,
   **Pool layout** draws the real pool around the start point, fits the abort boundary
   to it and puts an objective at its centre.
2. **Launch**: full mission or one objective, the YOLO server, cameras and UART.
   - **Check hardware** looks for the UART device, the cameras and the YOLO server
     before you launch.
   - **Launch nodes** starts everything, but the thrusters stay at neutral (1500).
   - **Pre-flight** then shows live whether the Pi, odometry, DVL lock, planner and
     YOLO are ready. The camera buttons show what each camera sees.
   - **Start mission** after a delay, for example 30 s, to put the AUV in the water.
     Positions count from the start point (0, 0), x straight ahead. With *Zero the
     position when the countdown ends* (on by default), where the AUV is at the end of
     the countdown becomes (0, 0) and its heading +x; **Zero position now** does the same
     at once. Without it, (0, 0) is where the AUV was when the Pi daemon started, and
     a mission that would start outside the abort boundary is refused. Zeroing needs
     the Pi daemon from this repository version or later.
   - **Abort & surface** ends the mission with the emergency surface.
   - **Stop nodes** cuts the thrusters at once.
3. **Live**: stage, time left, depth, heading, DVL, the Pi's state, objective results,
   thruster PWM, detections, and the track on the pool map. It updates while the
   laptop is connected.
4. **Results**: every run, with its verdict, the result and time of each objective,
   a stage timeline, the track, depth, heading and PWM plots (hover them to see where
   the AUV was), events, detections, and warnings and errors from the log. Add notes,
   download the files, or load the run's settings back into Setup.

### Detection video

Tick **Launch → Record the YOLO detection video** before launching. Mission control
records YOLO's own frames (`/vision/debug_image`, boxes and confidence already drawn)
and puts a panel beside each one: the time and stage, every detection (confidence,
centre, x/y error from the image centre in pixels, area, offset in metres), the guidance
setpoint (vx, vy, depth, yaw), the six thruster PWMs and the gripper, and the vehicle's
position, depth, altitude and DVL lock. A line from the image centre to each target shows
the error the servo is correcting.

The video runs in real time at the chosen frame rate (a frame is held until YOLO sends
the next; gaps longer than 5 s are cut). The top bar shows **REC video** while it records.
Under **Results** the run gets a player: playing it moves the cursor on the plots and the
map and fills a table with that frame's numbers; clicking a plot jumps the video there.
`video_frames.jsonl` has the same numbers for every frame, for your own analysis.

It uses H.264 MP4 when OpenCV can write it (Chrome, Edge and Firefox play it), else WebM;
if only MJPG works, download the file and open it in VLC. **Check hardware** reports which.
Expect roughly 2–5 MB a minute at 10 fps. Frames are recorded only while YOLO runs.

## Where things are kept

On the Jetson, in `mission_data/` next to `start-auv.sh` (`/ws/mission_data` in the
container):

```
mission_data/
  profiles/<name>.json                saved settings
  runs/<date-time>_<mode>/
    mission_config.yaml, guidance_params.yaml   exactly what the run used
    telemetry.jsonl                   status, odometry, setpoints, PWM, DVL, detections, events
    launch.log                        output of every node
    run.json, summary.json            settings, times, verdict
    detection_video.mp4               only if "Record the YOLO detection video" was on
    video_frames.jsonl, video.json    the numbers shown in each frame; codec, length, size
    bag/                              only if "Also record a rosbag" was on
  server.log
```

## How it works

- `server.py` is the HTTP server, built on the Python standard library only.
- `controller.py` handles runs, the launch process, the countdown, profiles and the
  checks.
- `ros_link.py` is the ROS node: live state, the recorder, commands and camera
  snapshots.
- `analysis.py` turns a recording into the results page.
- `config_tools.py` holds the checks and builds the `ros2 launch` command.

The planner is launched with `wait_for_start:=true`. It then holds the thrusters at
neutral until `start` arrives on `/mission/command`; `abort` on the same topic runs the
emergency surface. `/mission/status` reports each objective's result: `SUCCESS`,
`FAILED`, `TIMED_OUT`, `ABORTED`, `SKIPPED_FOR_TIME` or `STOPPED_FOR_TIME`.

Launches without `wait_for_start` start as before, by themselves. The UI can still
watch them, and Abort works.
