"""ROS side of mission control: live vehicle state, the run recorder, commands and camera snapshots."""
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path
from typing import Dict, Optional

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Empty, Float32, Int32, Int32MultiArray, String

from auv_interfaces.msg import ControlStatus, MotionSetpoint, TargetDetectionArray

from .video import VideoRecorder, image_to_bgr

CAMERA_TOPICS = {
    "front": "/vision/front/image",
    "bottom": "/vision/bottom/image",
    "annotated": "/vision/debug_image",
}
VIDEO_TOPIC = "/vision/debug_image"  # YOLO's frames with the boxes drawn
CAMERA_IDLE_SEC = 15.0  # stop decoding a camera nobody has looked at for this long
# Seconds between recorded samples, per topic. Changes of state are always recorded.
RECORD_PERIOD = {"odom": 0.2, "pwm": 0.5, "setpoint": 0.5, "altitude": 1.0, "detections": 0.5,
                 "status": 1.0, "control": 1.0, "dvl": 2.0}


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def image_to_jpeg(msg: Image, quality: int = 70) -> Optional[bytes]:
    import cv2
    import numpy as np

    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1, "bgra8": 4, "rgba8": 4}.get(msg.encoding)
    if channels is None or msg.height == 0 or msg.width == 0:
        return None
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = data.reshape(msg.height, msg.step)[:, : msg.width * channels]
    frame = rows.reshape(msg.height, msg.width, channels) if channels > 1 else rows
    if msg.encoding == "rgb8":
        frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    elif msg.encoding in ("bgra8", "rgba8"):
        frame = cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR if msg.encoding == "bgra8" else cv2.COLOR_RGBA2BGR)
    ok, encoded = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
    return encoded.tobytes() if ok else None


class Recorder:
    """Append-only JSON lines, flushed often so a power cut loses at most a second or two."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._file = None
        self._last: Dict[str, float] = {}
        self._last_value: Dict[str, object] = {}
        self._last_sync = 0.0

    def open(self, path: Path) -> None:
        with self._lock:
            self._close_locked()
            self._file = open(path, "a", encoding="utf-8", buffering=1)
            self._last.clear()
            self._last_value.clear()

    def close(self) -> None:
        with self._lock:
            self._close_locked()

    def _close_locked(self) -> None:
        if self._file is not None:
            try:
                self._file.flush()
                os.fsync(self._file.fileno())
            except (OSError, ValueError):
                pass
            self._file.close()
            self._file = None

    @property
    def active(self) -> bool:
        return self._file is not None

    def write(self, topic: str, data, change_key=None, force: bool = False) -> None:
        """Record now if forced, if change_key differs from last time, or if the topic's period passed."""
        with self._lock:
            if self._file is None:
                return
            now = time.time()
            changed = change_key is not None and self._last_value.get(topic) != change_key
            period = RECORD_PERIOD.get(topic, 0.0)
            if not (force or changed or now - self._last.get(topic, 0.0) >= period):
                return
            self._last[topic] = now
            if change_key is not None:
                self._last_value[topic] = change_key
            self._file.write(json.dumps({"t": round(now, 3), "topic": topic, "data": data},
                                        separators=(",", ":")) + "\n")
            if now - self._last_sync > 2.0:
                self._last_sync = now
                try:
                    os.fsync(self._file.fileno())
                except OSError:
                    pass


class MissionControlNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_control")
        self.recorder = Recorder()
        self._lock = threading.Lock()
        self._live: Dict[str, dict] = {}  # topic -> {"data": ..., "mono": ...}
        self.track = deque(maxlen=6000)  # (wall time, x, y, z, yaw) at 5 Hz: 20 minutes
        self._last_track = 0.0
        self._camera_wanted: Dict[str, float] = {}
        self._camera_subs = {}
        self._camera_frames: Dict[str, tuple] = {}  # name -> (jpeg, wall time)
        self.video = VideoRecorder()
        self._video_sub = None
        self._video_last = 0.0
        self._targets_by_stamp = deque(maxlen=30)  # (stamp ns, wall time, detections) for the video

        self._command_pub = self.create_publisher(String, "/mission/command", 10)
        self._reset_origin_pub = self.create_publisher(Empty, "/navigation/reset_origin", 10)
        self.create_subscription(String, "/mission/status", self._status_cb, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10)
        self.create_subscription(ControlStatus, "/control/status", self._control_cb, 10)
        self.create_subscription(MotionSetpoint, "/guidance/setpoint", self._setpoint_cb, 10)
        self.create_subscription(Int32MultiArray, "/thrusters/pwm", self._pwm_cb, 10)
        self.create_subscription(Bool, "/navigation/dvl_locked", self._dvl_cb, 10)
        self.create_subscription(Float32, "/navigation/altitude", self._altitude_cb, 10)
        self.create_subscription(TargetDetectionArray, "/vision/targets", self._targets_cb, 10)
        self.create_subscription(String, "/vision/active_camera", self._camera_cb, 10)
        self.create_subscription(Int32, "/gripper/pwm", self._gripper_cb, 10)
        self.create_timer(0.5, self._manage_cameras)
        self.create_timer(0.5, self._manage_video)

    # ---- live state ----
    def _set(self, topic: str, data) -> None:
        with self._lock:
            self._live[topic] = {"data": data, "mono": time.monotonic()}

    def live(self) -> Dict[str, dict]:
        now = time.monotonic()
        with self._lock:
            return {topic: {"data": v["data"], "age": round(now - v["mono"], 2)} for topic, v in self._live.items()}

    def age(self, topic: str) -> Optional[float]:
        with self._lock:
            entry = self._live.get(topic)
        return None if entry is None else time.monotonic() - entry["mono"]

    def send_command(self, command: str, repeats: int = 5) -> None:
        """Commands are repeated: a single lost message must not leave the AUV waiting."""
        for _ in range(repeats):
            self._command_pub.publish(String(data=command))
            time.sleep(0.05)

    def reset_origin(self, repeats: int = 3) -> None:
        """Ask the Pi (through the bridge) to make the present position (0, 0), facing +x."""
        for _ in range(repeats):
            self._reset_origin_pub.publish(Empty())
            time.sleep(0.05)

    def reset_track(self) -> None:
        self.track.clear()

    # ---- callbacks ----
    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self._set("status", data)
        key = (data.get("active_stage"), data.get("abort_reason"), data.get("mission_started"),
               json.dumps(data.get("objectives"), sort_keys=True), data.get("octagon_confirmed"))
        self.recorder.write("status", data, change_key=key)

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        data = {"x": p.x, "y": p.y, "z": p.z, "yaw": yaw_from_quaternion(msg.pose.pose.orientation),
                "vx": v.x, "vy": v.y, "vz": v.z}
        self._set("odom", data)
        now = time.time()
        if now - self._last_track >= 0.2:
            self._last_track = now
            self.track.append((round(now, 2), round(p.x, 3), round(p.y, 3), round(p.z, 3), round(data["yaw"], 3)))
        self.recorder.write("odom", {k: round(val, 4) for k, val in data.items()})

    def _control_cb(self, msg: ControlStatus) -> None:
        data = {"enabled": msg.enabled, "fault": msg.fault, "active_mode": msg.active_mode,
                "saturated": msg.thruster_saturated, "status_msg": msg.status_msg}
        self._set("control", data)
        self.recorder.write("control", data, change_key=(msg.enabled, msg.fault, msg.status_msg))

    def _setpoint_cb(self, msg: MotionSetpoint) -> None:
        data = {"valid": msg.valid, "mode": msg.mode, "vx_des": round(msg.vx_des, 3),
                "vy_des": round(msg.vy_des, 3), "z_des": round(msg.z_des, 3),
                "yaw_des": round(msg.yaw_des, 4), "yaw_rate_des": round(msg.yaw_rate_des, 4)}
        self._set("setpoint", data)
        self.recorder.write("setpoint", data, change_key=(msg.mode, msg.valid))

    def _pwm_cb(self, msg: Int32MultiArray) -> None:
        data = [int(p) for p in msg.data]
        self._set("pwm", data)
        self.recorder.write("pwm", data)

    def _dvl_cb(self, msg: Bool) -> None:
        self._set("dvl", bool(msg.data))
        self.recorder.write("dvl", bool(msg.data), change_key=bool(msg.data))

    def _altitude_cb(self, msg: Float32) -> None:
        self._set("altitude", round(float(msg.data), 3))
        self.recorder.write("altitude", round(float(msg.data), 3))

    def _targets_cb(self, msg: TargetDetectionArray) -> None:
        camera = msg.header.frame_id.replace("_camera", "") or "?"
        data = [{"class": d.class_name, "conf": round(float(d.confidence), 3), "camera": camera,
                 "u": round(float(d.center_u_px), 1), "v": round(float(d.center_v_px), 1),
                 "x": round(float(d.relative_offset_body.x), 2), "y": round(float(d.relative_offset_body.y), 2),
                 "z": round(float(d.relative_offset_body.z), 2)}
                for d in msg.detections]
        self._set("targets", data)
        if data:
            self.recorder.write("detections", data)
        if self.video.active:
            full = [dict(d, err_u=round(float(m.err_u_px), 1), err_v=round(float(m.err_v_px), 1),
                         area=round(float(m.area_px)), w=round(float(m.width_px)), h=round(float(m.height_px)))
                    for d, m in zip(data, msg.detections)]
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            with self._lock:
                self._targets_by_stamp.append((stamp, time.time(), full))

    def _camera_cb(self, msg: String) -> None:
        self._set("camera", msg.data)
        self.recorder.write("camera", msg.data, change_key=msg.data)

    def _gripper_cb(self, msg: Int32) -> None:
        self._set("gripper", int(msg.data))
        self.recorder.write("gripper", int(msg.data), change_key=int(msg.data))

    # ---- detection video, subscribed only while a run records one ----
    def start_video(self, run_dir: Path, fps: float) -> None:
        self._video_last = 0.0
        with self._lock:
            self._targets_by_stamp.clear()
        self.video.start(run_dir, fps)

    def stop_video(self) -> Optional[dict]:
        return self.video.stop()

    def _manage_video(self) -> None:
        if self.video.active and self._video_sub is None:
            self._video_sub = self.create_subscription(Image, VIDEO_TOPIC, self._video_cb, qos_profile_sensor_data)
        elif not self.video.active and self._video_sub is not None:
            self.destroy_subscription(self._video_sub)
            self._video_sub = None

    def _detections_for(self, msg: Image) -> list:
        """The detections YOLO published for this very image (same header stamp)."""
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self._lock:
            entries = list(self._targets_by_stamp)
        for entry_stamp, _, dets in reversed(entries):
            if stamp and entry_stamp == stamp:
                return dets
        # No exact match (stamps not set): the latest detections, if recent
        if entries and time.time() - entries[-1][1] < 0.5:
            return entries[-1][2]
        return []

    def _video_cb(self, msg: Image) -> None:
        now = time.time()
        fps = float((self.video.status() or {}).get("fps") or 10.0)
        if now - self._video_last < 0.9 / fps:
            return  # YOLO is faster than the video: skip the extra frames
        self._video_last = now
        try:
            image = image_to_bgr(msg)
        except Exception as exc:  # a bad frame must not kill the node
            self.get_logger().warn(f"Could not decode a video frame: {exc}", throttle_duration_sec=10.0)
            return
        if image is None:
            return
        live = self.live()

        def value(topic):
            entry = live.get(topic)
            return None if entry is None or entry["age"] > 2.0 else entry["data"]

        status = value("status") or {}
        odom = value("odom")
        info = {
            "t": round(now, 3),
            "run_t": round(now - (self.video.run_t0 or now), 2),
            "stage": status.get("active_stage"),
            "camera": value("camera"),
            "detections": self._detections_for(msg),
            "setpoint": value("setpoint"),
            "pwm": value("pwm"),
            "gripper": value("gripper"),
            "odom": {k: round(v, 3) for k, v in odom.items()} if odom else None,
            "altitude": value("altitude"),
            "dvl": value("dvl"),
            "control": value("control"),
        }
        self.video.add(image, info)

    # ---- camera snapshots, decoded only while someone is watching ----
    def want_camera(self, name: str) -> Optional[tuple]:
        if name not in CAMERA_TOPICS:
            return None
        with self._lock:
            self._camera_wanted[name] = time.monotonic()
            return self._camera_frames.get(name)

    def _manage_cameras(self) -> None:
        now = time.monotonic()
        with self._lock:
            wanted = {n for n, t in self._camera_wanted.items() if now - t < CAMERA_IDLE_SEC}
        for name in wanted - set(self._camera_subs):
            self._camera_subs[name] = self.create_subscription(
                Image, CAMERA_TOPICS[name], lambda msg, n=name: self._image_cb(n, msg), qos_profile_sensor_data)
        for name in set(self._camera_subs) - wanted:
            self.destroy_subscription(self._camera_subs.pop(name))
            with self._lock:
                self._camera_frames.pop(name, None)

    def _image_cb(self, name: str, msg: Image) -> None:
        with self._lock:
            previous = self._camera_frames.get(name)
        if previous is not None and time.time() - previous[1] < 0.4:
            return  # at most ~2 frames a second over Wi-Fi
        try:
            jpeg = image_to_jpeg(msg)
        except Exception as exc:  # a bad frame must not kill the node
            self.get_logger().warn(f"Could not encode {name} frame: {exc}", throttle_duration_sec=10.0)
            return
        if jpeg is not None:
            with self._lock:
                self._camera_frames[name] = (jpeg, time.time())
