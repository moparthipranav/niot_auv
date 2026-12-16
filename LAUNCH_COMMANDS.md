# NIOT SAVe AUV — Launch & Testing Commands

Replace the YOLO placeholder with your board IP before running:
- `<YOLO_JETSON_IP>` — e.g. `10.36.144.164` or `192.168.55.100`

The Mission Jetson and Raspberry Pi communicate over UART, not Wi-Fi. Connect
Jetson TX to Pi RX, Jetson RX to Pi TX, and share ground. Use 3.3 V TTL UART
only (never RS-232 or 5 V); enable the UART hardware and disable its serial
console on the Pi. The default devices are `/dev/ttyTHS1` on Jetson and
`/dev/serial0` on Pi, at 460800 baud. Override these if your boards expose
different UART device names.

---

## 0. Mission Control UI (recommended for pool runs)

Configure, launch, start, watch and review runs from a browser on the laptop. On the
mission Jetson:
```bash
sudo ./start-mission-ui.sh          # then open the printed http://<jetson-ip>:8080
sudo ./start-mission-ui.sh --stop   # stops the UI and any nodes it launched
```
Start the YOLO server (section 1) and the Pi daemon (section 2) as usual, then use the
Setup → Launch → Live → Results tabs. The mission keeps running and recording when the
Wi-Fi drops underwater. Details: `src/auv_mission_control/README.md`.

---

## 1. YOLO Inference Server (YOLO Jetson)

### Start TensorRT `.engine` Server
```bash
cd ~/niot_auv
sudo docker run --rm -it --network host --runtime=nvidia \
  -v "$PWD/models:/models:ro" \
  --entrypoint python3 \
  niot-auv-yolo:jetson /opt/auv/inference_server.py --model /models/best.engine
```

### Start Dummy/Mock Server (No GPU, Returns `[]`)
```bash
sudo docker run --rm -it --network host \
  --entrypoint python3 \
  niot-auv-yolo:jetson /opt/auv/inference_server.py --mock
```

### Warm Up TensorRT (Run Once from Mission Jetson Container)
```bash
python3 -c "import numpy as np; from auv_vision.inference_client import InferenceClient; img = np.zeros((480, 640, 3), dtype=np.uint8); print('Warmup done:', InferenceClient('<YOLO_JETSON_IP>', 8765, timeout=60.0).detect(img))"
```

---

## 2. Raspberry Pi 4 (`pi4_control_daemon.py`)

Start `pigpiod` once after boot:
```bash
sudo pigpiod
```

### Real Pool / Tank Test (INS + DVL + Bar30 + Trims + Thrusters)
```bash
python3 pi4_control_daemon.py --serial-port /dev/serial0 --serial-baud 460800
```

### Air / Bench Test (Real Sensors, No Buoyancy Trims)
```bash
python3 pi4_control_daemon.py --serial-port /dev/serial0 --serial-baud 460800 --no-trim
```

### Bench Test Without Sensors (Fake Odometry, Thrusters Active)
```bash
python3 pi4_control_daemon.py --serial-port /dev/serial0 --serial-baud 460800 --fake-odom --no-trim
```

### Safe Dry-Run (No `pigpio` Output, Props Never Spin)
```bash
python3 pi4_control_daemon.py --serial-port /dev/serial0 --serial-baud 460800 --fake-odom --no-trim --dry-run
```

### Raspberry Pi 5 alternative

For the Pi 5 I/O daemon, use the same UART wiring and baud rate:
```bash
python3 pi5_io_daemon.py --serial-port /dev/serial0 --serial-baud 460800
```
On the Jetson, run its ROS bridge with the matching UART:
```bash
ros2 run auv_navigation auv_sensors --ros-args \
  -p serial_port:=/dev/ttyTHS1 -p serial_baud:=460800
```

---

## 3. Mission Planner Jetson (Enter Container & Build)

```bash
cd ~/niot_auv
./start-auv.sh
```

Inside the container (run once after code/launch changes):
```bash
colcon build --symlink-install --packages-select auv_interfaces auv_actuation auv_navigation auv_guidance auv_vision auv_mission_planner auv_mission_control
source install/setup.bash
```

*(Note: Swap `bin_class:=1 target_marker_class:=0` below if `1` is the bin and `0` is the target marker in your YOLO model.)*

---

## 4. Mission Launch Commands (Inside Container)

### A. Full Mission Test (All Objectives)
```bash
ros2 launch auv_mission_planner auv_full.launch.py \
  launch_yolo:=false \
  use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> \
  inference_port:=8765 \
  bin_class:=0 \
  target_marker_class:=1 \
  serial_port:=/dev/ttyTHS1 \
  serial_baud:=460800
```

### B. Bin-Dropping Test WITH Transit (`TRANSIT -> FIND BIN -> ALIGN MARKER -> DROP -> SURFACE`)
```bash
ros2 launch auv_mission_planner auv_bin_drop_test.launch.py \
  down_camera:=/dev/video0 \
  launch_yolo:=false \
  use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> \
  inference_port:=8765 \
  bin_class:=0 \
  target_marker_class:=1 \
  serial_port:=/dev/ttyTHS1 \
  serial_baud:=460800 \
  skip_transit:=false
```

### C. Bin-Dropping Test WITHOUT Transit (Direct Align & Drop Over Bin)
```bash
ros2 launch auv_mission_planner auv_bin_drop_test.launch.py \
  down_camera:=/dev/video0 \
  launch_yolo:=false \
  use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> \
  inference_port:=8765 \
  bin_class:=0 \
  target_marker_class:=1 \
  serial_port:=/dev/ttyTHS1 \
  serial_baud:=460800 \
  skip_transit:=true
```

### D. Other Single-Objective Tests (`buoy_approach`, `gate_pass`, `torpedo_target`)
```bash
ros2 launch auv_mission_planner auv_task_test.launch.py \
  objective_id:=gate_pass \
  launch_yolo:=false \
  use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> \
  inference_port:=8765 \
  serial_port:=/dev/ttyTHS1 \
  serial_baud:=460800 \
  skip_transit:=false
```

---

## 5. Component-Only & Bench Testing

### Standalone Camera + Remote YOLO (No Mission Planner)
```bash
ros2 launch auv_mission_planner auv_base.launch.py \
  objective_id:=marker_bin_drop \
  down_camera:=/dev/video0 \
  use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> \
  bin_class:=0 \
  target_marker_class:=1
```
Activate the bottom camera in a second terminal (`./start-auv.sh`):
```bash
ros2 topic pub --once /vision/active_camera std_msgs/msg/String "{data: 'bottom'}"
```

### Desk Test Without Pi 4 (Fake Odometry + Fake Control Status)
Make sure `pi4_control_daemon.py` is **stopped** on the Pi 4, then run in two separate terminals (`./start-auv.sh`):
```bash
# Terminal A — Fake /odometry/filtered (30 Hz)
ros2 topic pub -r 30 /odometry/filtered nav_msgs/msg/Odometry "{
  header: {frame_id: 'map'},
  child_frame_id: 'base_link',
  pose: {pose: {position: {x: 10.0, y: 14.0, z: 1.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}},
  twist: {twist: {linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}}
}"

# Terminal B — Fake /control/status (10 Hz)
ros2 topic pub -r 10 /control/status auv_interfaces/msg/ControlStatus "{
  enabled: true,
  fault: false,
  active_mode: 'VISUAL_SERVO',
  thruster_saturated: false,
  status_msg: 'Running'
}"
```

### Test From a Recorded Video File & Save Setpoints to CSV
```bash
# Terminal 1 — Launch without live camera
ros2 launch auv_mission_planner auv_bin_drop_test.launch.py \
  launch_vision:=false launch_yolo:=false use_remote_yolo:=true \
  inference_host:=<YOLO_JETSON_IP> bin_class:=0 target_marker_class:=1 skip_transit:=true

# Terminal 2 — Play video into /vision/bottom/image
ros2 run auv_vision camera_publisher --ros-args \
  -p video_source:=/ws/bin_detection.avi \
  -p image_topic:=/vision/bottom/image

# Terminal 3 — Save setpoints to CSV
ros2 topic echo --csv /guidance/setpoint > /ws/src/setpoints.csv
```

---

## 6. Monitoring, RQT & Recording (Second Terminal via `./start-auv.sh`)

```bash
# Mission stage & health
ros2 topic echo /mission/status std_msgs/msg/String

# Setpoints sent to Pi 4
ros2 topic echo /guidance/setpoint

# Thruster + gripper PWMs [T1..T7] from Pi 4
ros2 topic echo /thrusters/pwm
ros2 topic echo /gripper/pwm

# Control status & odometry
ros2 topic echo /control/status auv_interfaces/msg/ControlStatus
ros2 topic hz /odometry/filtered

# Vision detections
ros2 topic echo /vision/targets auv_interfaces/msg/TargetDetectionArray
```

### RQT Visuals & Live Plots
```bash
# Annotated YOLO video
ros2 run rqt_image_view rqt_image_view /vision/debug_image

# Raw bottom camera
ros2 run rqt_image_view rqt_image_view /vision/bottom/image

# Live plot of T1–T6 thrusters + T7 gripper
ros2 run rqt_plot rqt_plot \
  /thrusters/pwm/data[0] /thrusters/pwm/data[1] \
  /thrusters/pwm/data[2] /thrusters/pwm/data[3] \
  /thrusters/pwm/data[4] /thrusters/pwm/data[5] \
  /thrusters/pwm/data[6]
```

### Record a Pool Run (`ros2 bag`)
```bash
ros2 bag record -o pool_run \
  /vision/debug_image /vision/targets \
  /odometry/filtered /guidance/setpoint \
  /thrusters/pwm /gripper/pwm /control/status /mission/status
```
