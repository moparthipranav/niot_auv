# Two container vision deployment

The ROS container keeps `camera_publisher`, `object_detector`, depth/XYZ math,
debug overlays, and mission topics. The YOLO container runs the unchanged
Ultralytics model and tracking call. The containers exchange one JPEG frame and
a JSON detection list per request over TCP port **8765**. Both should use host
networking on the Jetson, so `127.0.0.1` is the default server address.

## Build and start the Jetson YOLO container

From the repository root, with Docker configured for the Jetson Nano:

```sh
docker build -f docker/yolo/Dockerfile -t niot-auv-yolo:jetson .
docker run --rm -it --network host \
  -v "$PWD/models:/models:ro" \
  niot-auv-yolo:jetson --model /models/best.pt
```

Build on the Nano itself for its native architecture. When building from an
amd64 PC for the Nano, use Docker Buildx with `--platform linux/arm64` and
ensure the Jetson base image is available for that platform.

Change the host `models` path and model filename to the existing model's
location. This image adds only `inference_server.py` to the supplied Jetson
Ultralytics image; it does not install ROS or replace Python, PyTorch,
Ultralytics, CUDA, or TensorRT.

## Build and start the ROS container

Build the ROS 2 Jazzy workspace in the ROS image as you currently do, including
`auv_vision` and `auv_mission_planner`. Start the ROS container with host
networking and the camera device/source it uses, then source the workspace:

```sh
docker run --rm -it --network host --device=/dev/video0 \
  -v /path/to/ros-workspace:/workspace \
  YOUR_ROS_JAZZY_IMAGE bash
```

Inside that container, in terminals with the ROS environment and workspace
sourced, start the nodes:

```sh
ros2 run auv_vision camera_publisher
ros2 run auv_vision object_detector --ros-args \
  -p inference_host:=127.0.0.1 -p inference_port:=8765
```

Start the control layer, buoy task node, and mission sequencer in separate
sourced terminals:

```sh
ros2 run auv_mission_planner reactive_control_layer
ros2 run auv_mission_planner mission_task_node --ros-args \
  -p target_buoy_color:=red
ros2 run auv_mission_planner mission_sequencer_node
```

The sequencer enables control and selects the `buoy` source during buoy
interaction. `mission_task_node` waits for `/mission/active_task=buoy`, reads
the stamped detections and depth/DVL topics, and publishes its combined request
to `/control/requests/buoy`. The reactive control layer arbitrates that request
and sends the selected Twist to `/control/selected_cmd_vel` and the configured
UART. Use the existing mission-start signal to begin the sequencer; the buoy
task node deliberately does not enable actuators by itself.

After checking the vehicle is secured and the command topics are correct, start
the sequencer with:

```sh
ros2 topic pub --once /mission/start std_msgs/msg/Bool "{data: true}"
```

The detector publishes `/vision/detections` as a `std_msgs/String` containing
JSON with the camera `stamp`, `frame_width`, `frame_height`, and raw YOLO
`detections` array. Each detection includes its class name, confidence, and
bounding box. Color-specific labels such as `red_buoy`, `green_buoy`, and
`yellow_buoy` are required; a generic `buoy` class cannot distinguish the
three targets. If model labels differ, configure matching parameters, e.g.:

```sh
ros2 run auv_mission_planner mission_task_node --ros-args \
  -p target_buoy_color:=red \
  -p red_class_names:="red_target,buoy_red"
```

The task node uses `/sensors/dvl_valid` and `/sensors/dvl_velocity` for
task-relative distance telemetry, and `/sensors/depth` for depth telemetry.
With Docker host networking, both containers share the host network namespace;
the ROS detector connects to the YOLO server at `127.0.0.1:8765`. The listener
binds to `0.0.0.0:8765`.

## Test the TCP link on a PC

The mock server requires Python OpenCV and NumPy, but imports no Ultralytics or
CUDA libraries. In a PC environment that has `cv2` and `numpy`:

```sh
python3 src/auv_vision/auv_vision/inference_server.py --mock
```

In another terminal, submit any readable image:

```sh
python3 src/auv_vision/auv_vision/inference_client.py sample.jpg
```

The mock server decodes the JPEG and returns `[]`; this checks framing and TCP
connectivity only. Inference with the Jetson GPU and the deployed model must be
checked on the Jetson.

The wire format is a 4-byte unsigned network-order payload length followed by
JPEG bytes. The response uses the same 4-byte length followed by UTF-8 JSON:
an array of detections, each with `class_id`, `class_name`, `confidence`,
`x1`, `y1`, `x2`, and `y2` (plus the optional tracking ID).

## Test bin alignment and payload release

The classical OpenCV detector is a separate ROS 2 node. It processes every
`/camera/image_raw` frame and publishes one `auv_interfaces/msg/BinDetection`
message to `/vision/bin_detection`, including explicit `detected` and
`marker_detected` flags when either target is absent. `x` and `y` are normalized
image offsets of the marker center (range -1 to 1), `z` is the estimated
camera-to-bin range in metres, `yaw` is the bin's image-plane orientation in
radians, and `confidence` is the marker classifier's vote confidence. The
message header carries the camera measurement timestamp. Its `z` field is a
range measurement in metres, not a reactive-control command; vertical motion is
sent separately as `Twist.linear.z`.

Configure `bin_width` to the measured physical bin width and `fx` to the
camera's calibrated horizontal focal length in pixels for the actual image
size. The width-based range is approximate and assumes the bin's measured
width is visible without substantial perspective foreshortening. Range is
zero when calibration is missing or invalid; the mission tree can still
observe the image offsets, but will not descend or release on an invalid range.
The dropper tree requires a fresh bin detection to remain valid for one second
before it starts alignment. It can align on the bin outline before the marker is
classified; it holds position after alignment until the marker is detected with
confidence of at least 0.2. Measurements must be no older than 0.75 seconds.
After reaching the configured drop range, it releases only while the target
marker and its detection remain valid. The gripper-open command is held for
two seconds; no separate vehicle-stability topic is required.

Build and source the ROS workspace on the Jetson, then run these commands in
separate sourced terminals. Replace the example bin width with its measured
value and use the correct camera index:

```sh
cd /path/to/niot_auv
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to auv_vision auv_mission_planner
source install/setup.bash
```

In separate terminals with the ROS workspace sourced:

```sh
ros2 run auv_vision camera_publisher --ros-args \
  -p video_source:=/videos/test.mp4
ros2 run auv_vision bin_detection --ros-args \
  -p bin_width:=0.30 -p fx:=620.5
ros2 run auv_mission_planner dropper_mission_node
```

For a standalone dropper-tree bench test without the sequencer, activate its
task in another terminal:

```sh
ros2 topic pub --once /mission/active_task std_msgs/msg/String "{data: dropper}"
```

First observe detections and requested motion without enabling the actuators:

```sh
ros2 topic echo /vision/bin_detection
ros2 topic echo /control/requests/dropper
ros2 topic echo /control/selected_command_vel
ros2 topic echo /control/status
ros2 run rqt_image_view rqt_image_view
```

In `rqt_image_view`, select `/vision/bin_detection/debug_image` to see the live
bin outline, marker outline/classification, and estimated offsets, range, and
confidence. Frames where no bin is found are labeled accordingly. The image
topic can be changed with the `debug_image_topic` parameter.

The dropper tree sweeps only when the bin is not detected or its measurement is
stale. Once the bin has been continuously detected for one second, it centers
over the detected bin/marker location. If the marker is not yet classified, it
holds position rather than resuming the sweep. With a confident marker and a
valid range, it descends to a 0.40 m measured range, then pulses
`/actuators/gripper_open`. Release is one-shot. The tree
publishes movement requests on `/control/requests/dropper` and the release
command on `/actuators/gripper_open`; the reactive control layer must remain
disabled until the commands have been observed and the vehicle is secured.

## Run the mission sequencer

The planner installs `mission_sequencer_node` as a ROS 2 executable. Run the
vision, navigation, reactive-control, and mission behavior nodes required by
the selected mission in separate sourced terminals, then start the sequencer.
For an automatic start:

```sh
ros2 run auv_mission_planner mission_sequencer_node --ros-args \
  -p auto_start:=true
```

To wait for an explicit start command instead, omit `auto_start` and publish
`true` once on `/mission/start`. The buoy, gate, dropper, and torpedo behavior
nodes publish their completion on `/mission/task_completed`, which lets the
sequencer advance after each task. The sequencer reads the bin's detected flag
from `/vision/bin_detection`; the bin detector and dropper node must both be
running for bin alignment and payload placement.

Run the reactive control layer on the computer whose UART is physically
connected to the Raspberry Pi (the default `/dev/ttyTHS1` is a Jetson Nano
UART). Start it disabled while checking the topic wiring:

```sh
ros2 run auv_mission_planner reactive_control_layer --ros-args \
  -p enabled:=false -p serial_port:=/dev/ttyTHS1 \
  -p serial_baud:=115200
```

This is the legacy binary-frame controller path. It must not be run at the
same time as `jetson_pi_bridge` or `auv_sensors` on the same UART; those nodes
use a different newline-delimited JSON protocol.

When `/mission/active_task` is `dropper`, the dropper node selects `dropper` as
the reactive controller source and publishes its movement requests on
`/control/requests/dropper`. The controller publishes the selected command on
both `/control/selected_cmd_vel` (legacy) and `/control/selected_command_vel`,
and transmits six-axis motion plus gripper state over UART. It starts disabled
and sends stop frames until enabled. Configure `serial_port` and `serial_baud`
for the actual connection. The Raspberry Pi receiver must decode the matching
16-byte `0xAA 0x55` frame; that receiver is outside this repository and has not
been verified here.

For a physical test, secure the AUV and clear the actuator mechanism first.
Start the controller and dropper mission node while disabled, activate
`dropper` with `/mission/active_task`, and confirm `/control/status` reports
`source=dropper` while inspecting the requested and selected command topics.
The selected command remains zero until `/control/enable` is true. Only after
the Raspberry Pi receiver and actuators are ready, publish enable from a ROS 2
terminal on the same domain:

```sh
ros2 topic pub --once /control/enable std_msgs/msg/Bool "{data: true}"
```
