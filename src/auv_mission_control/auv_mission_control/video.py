"""Detection video: YOLO's annotated frames with the numbers that moved the thrusters beside them.

Each frame from /vision/debug_image (boxes, class and confidence already drawn by the
detector) gets a panel with the detections, the guidance setpoint, the thruster PWM and
the vehicle state at that moment. The frames go to a video file in the run folder, and
the same numbers, one line per frame, to video_frames.jsonl.

The video runs at a fixed frame rate in real time: a frame is repeated until the next
one arrives, so video time + video.json's t0 is the wall time of the run.
"""
import json
import math
import queue
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

# Tried in order: the first two play in the browser, the others only after download
CODECS = (
    ("avc1", "mp4", "video/mp4", True),
    ("VP80", "webm", "video/webm", True),
    ("mp4v", "mp4", "video/mp4", False),
    ("MJPG", "avi", "video/x-msvideo", False),
)
VIDEO_NAMES = tuple(f"detection_video.{ext}" for ext in sorted({c[1] for c in CODECS}))
FRAMES_FILE = "video_frames.jsonl"
INFO_FILE = "video.json"
PANEL_WIDTH = 330
MIN_HEIGHT = 480
MAX_REPEAT_SEC = 5.0  # longer gaps (camera or YOLO not running) are skipped, not filled
QUEUE_SIZE = 30

WHITE = (255, 255, 255)
GREY = (170, 170, 170)
YELLOW = (0, 220, 255)
GREEN = (80, 220, 80)
RED = (60, 60, 255)
CYAN = (255, 220, 0)


def image_to_bgr(msg):
    """sensor_msgs/Image to a BGR numpy array, or None for an encoding we do not handle."""
    import cv2
    import numpy as np

    channels = {"bgr8": 3, "rgb8": 3, "mono8": 1, "bgra8": 4, "rgba8": 4}.get(msg.encoding)
    if channels is None or msg.height == 0 or msg.width == 0:
        return None
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    rows = data.reshape(msg.height, msg.step)[:, : msg.width * channels]
    frame = rows.reshape(msg.height, msg.width, channels) if channels > 1 else rows
    if msg.encoding == "rgb8":
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    if msg.encoding == "mono8":
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    if msg.encoding in ("bgra8", "rgba8"):
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR if msg.encoding == "bgra8" else cv2.COLOR_RGBA2BGR)
    return frame.copy()


def _f(value, fmt: str = "+.2f", missing: str = "-") -> str:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return missing
    return missing if not math.isfinite(value) else format(value, fmt)


def panel_lines(info: dict) -> List[tuple]:
    """(text, colour) lines of the data panel for one frame."""
    lines = [
        (f"t {_f(info.get('run_t'), '.1f')} s   {time.strftime('%H:%M:%S', time.localtime(info['t']))}", WHITE),
        (f"stage {info.get('stage') or '-'}", YELLOW),
        (f"camera {info.get('camera') or '-'}", GREY),
        ("", WHITE),
    ]
    dets = info.get("detections") or []
    lines.append((f"DETECTIONS ({len(dets)})", CYAN))
    if not dets:
        lines.append(("  none", GREY))
    for d in dets[:4]:
        lines.append((f"  {d['class']}  conf {_f(d['conf'], '.2f')}", GREEN))
        lines.append((f"   centre u {_f(d['u'], '.0f')} v {_f(d['v'], '.0f')} px", WHITE))
        lines.append((f"   err x {_f(d['err_u'], '+.0f')} y {_f(d['err_v'], '+.0f')} px", WHITE))
        line = f"   area {_f(d['area'], '.0f')} px2"
        if any(d.get(k) for k in ("x", "y", "z")):
            line += f"  off {_f(d['x'])},{_f(d['y'])} m"
        lines.append((line, GREY))
    if len(dets) > 4:
        lines.append((f"  ... {len(dets) - 4} more", GREY))
    lines.append(("", WHITE))

    sp = info.get("setpoint") or {}
    lines.append((f"GUIDANCE  {sp.get('mode', '-')}{'' if sp.get('valid', True) else ' (invalid)'}", CYAN))
    lines.append((f"  vx {_f(sp.get('vx_des'))}  vy {_f(sp.get('vy_des'))} m/s", WHITE))
    lines.append((f"  z {_f(sp.get('z_des'), '.2f')} m  yaw {_f(_deg(sp.get('yaw_des')), '+.0f')} deg", WHITE))
    lines.append((f"  yaw rate {_f(_deg(sp.get('yaw_rate_des')), '+.1f')} deg/s", WHITE))
    lines.append(("", WHITE))

    pwm = list(info.get("pwm") or [])
    lines.append(("THRUSTERS (PWM us)", CYAN))
    if pwm:
        pwm += [None] * (7 - len(pwm))
        for a, b in ((0, 1), (2, 3), (4, 5)):
            lines.append((f"  T{a + 1} {_pwm(pwm[a])}   T{b + 1} {_pwm(pwm[b])}", WHITE))
        grip = pwm[6] if pwm[6] is not None else info.get("gripper")
        if grip is not None:
            lines.append((f"  grip {_pwm(grip)}", GREY))
    else:
        lines.append(("  no data", GREY))
    lines.append(("", WHITE))

    odom = info.get("odom") or {}
    lines.append(("VEHICLE", CYAN))
    lines.append((f"  x {_f(odom.get('x'))}  y {_f(odom.get('y'))} m", WHITE))
    lines.append((f"  depth {_f(odom.get('z'), '.2f')} m  alt {_f(info.get('altitude'), '.2f')} m", WHITE))
    lines.append((f"  yaw {_f(_deg(odom.get('yaw')), '+.0f')} deg  v {_f(odom.get('vx'))},{_f(odom.get('vy'))}", WHITE))
    dvl = info.get("dvl")
    lines.append((f"  DVL {'lock' if dvl else 'NO LOCK' if dvl is False else '-'}", GREEN if dvl else RED if dvl is False else GREY))
    control = info.get("control") or {}
    if control:
        state = "FAULT " if control.get("fault") else ("on " if control.get("enabled") else "off ")
        lines.append((f"  control {state}{control.get('status_msg', '')}"[:44], RED if control.get("fault") else GREY))
    return lines


def _deg(rad):
    try:
        return math.degrees(float(rad))
    except (TypeError, ValueError):
        return None


def _pwm(value) -> str:
    return "-" if value is None else f"{int(value):4d}"


def compose(image, info: dict, size: Optional[tuple] = None):
    """The camera image with an error line from the image centre to each target, and the panel."""
    import cv2
    import numpy as np

    h, w = image.shape[:2]
    cx, cy = w // 2, h // 2
    cv2.drawMarker(image, (cx, cy), WHITE, cv2.MARKER_CROSS, 18, 1)
    for d in info.get("detections") or []:
        try:
            u, v = int(round(d["u"])), int(round(d["v"]))
        except (TypeError, ValueError):
            continue
        cv2.line(image, (cx, cy), (u, v), CYAN, 1, cv2.LINE_AA)
        cv2.circle(image, (u, v), 4, CYAN, -1)

    height = max(h, MIN_HEIGHT)
    canvas = np.zeros((height, w + PANEL_WIDTH, 3), dtype=np.uint8)
    canvas[:h, :w] = image
    canvas[:, w:] = (32, 26, 22)
    y = 20
    for text, colour in panel_lines(info):
        if y > height - 6:
            break
        if text:
            cv2.putText(canvas, text, (w + 8, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colour, 1, cv2.LINE_AA)
        y += 17
    if size is not None and (canvas.shape[1], canvas.shape[0]) != size:
        canvas = cv2.resize(canvas, size)
    return canvas


def open_writer(base: Path, fps: float, size: tuple, codecs=CODECS):
    """The first codec OpenCV can write: (writer, path, codec, mime, plays_in_browser)."""
    import cv2

    for fourcc, ext, mime, browser in codecs:
        path = base.with_suffix("." + ext)
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*fourcc), fps, size)
        if writer.isOpened():
            return writer, path, fourcc, mime, browser
        writer.release()
        if path.exists() and path.stat().st_size == 0:
            path.unlink()
    raise RuntimeError("OpenCV could not open a video writer for any codec")


def writer_check() -> tuple:
    """("ok" | "warn" | "fail", detail): can OpenCV write a video here, and will the browser play it."""
    import tempfile

    try:
        import cv2  # noqa: F401
    except ImportError as exc:
        return "fail", f"OpenCV is not installed: {exc}"
    with tempfile.TemporaryDirectory() as tmp:
        try:
            writer, _, codec, _, browser = open_writer(Path(tmp) / "probe", 5.0, (64, 48))
        except RuntimeError as exc:
            return "fail", str(exc)
        writer.release()
    if browser:
        return "ok", f"OpenCV writes {codec}, which plays in the browser"
    return "warn", f"Only {codec} works here: download the video to watch it"


class VideoRecorder:
    """Frames in from the ROS thread, written by a worker thread so ROS callbacks never wait."""

    def __init__(self, log: Optional[Callable[[str, str], None]] = None) -> None:
        self._lock = threading.Lock()
        self._queue: Optional[queue.Queue] = None
        self._thread: Optional[threading.Thread] = None
        self.log = log or (lambda kind, text: None)
        self._stats: Dict[str, object] = {}
        self.run_t0: Optional[float] = None

    @property
    def active(self) -> bool:
        return self._queue is not None

    def status(self) -> Optional[dict]:
        with self._lock:
            return dict(self._stats) if self._queue is not None else None

    def start(self, run_dir: Path, fps: float = 10.0) -> None:
        self.stop()
        fps = min(30.0, max(1.0, float(fps or 10.0)))
        with self._lock:
            self._queue = queue.Queue(maxsize=QUEUE_SIZE)
            self._stats = {"fps": fps, "frames_in": 0, "frames_written": 0, "dropped": 0,
                           "started_at": time.time(), "file": None, "error": None}
            self.run_t0 = time.time()
            self._thread = threading.Thread(target=self._work, args=(Path(run_dir), fps, self._queue),
                                            daemon=True, name="video-writer")
            self._thread.start()

    def stop(self, timeout: float = 15.0) -> Optional[dict]:
        with self._lock:
            q, thread = self._queue, self._thread
            self._queue = self._thread = None
        if q is None:
            return None
        q.put(None)  # blocks at most until the writer takes a frame
        if thread is not None:
            thread.join(timeout)
        return dict(self._stats)

    def add(self, image, info: dict) -> None:
        """Called from the ROS thread with the decoded frame and its numbers."""
        q = self._queue
        if q is None:
            return
        try:
            q.put_nowait((image, info))
            with self._lock:
                self._stats["frames_in"] = int(self._stats["frames_in"]) + 1
        except queue.Full:
            with self._lock:
                self._stats["dropped"] = int(self._stats["dropped"]) + 1

    # ---- worker thread ----
    def _work(self, run_dir: Path, fps: float, q: queue.Queue) -> None:
        writer = path = None
        frames_file = None
        size = None
        written = 0
        t0 = None
        last = None
        try:
            while True:
                item = q.get()
                if item is None:
                    break
                image, info = item
                try:
                    frame = compose(image, info, size)
                except Exception as exc:  # one bad frame must not end the recording
                    self._set(error=f"frame skipped: {exc}")
                    continue
                if writer is None:
                    h, w = frame.shape[:2]
                    size = (w - w % 2, h - h % 2)  # H.264 needs even sizes
                    if (w, h) != size:
                        frame = frame[: size[1], : size[0]]
                    writer, path, codec, mime, browser = open_writer(run_dir / "detection_video", fps, size)
                    frames_file = open(run_dir / FRAMES_FILE, "a", encoding="utf-8", buffering=1)
                    t0 = info["t"]
                    self._set(file=path.name, codec=codec, mime=mime, browser=browser, t0=t0,
                              width=size[0], height=size[1])
                    self.log("video", f"Recording the detection video ({codec}, {path.name})")
                elif (frame.shape[1], frame.shape[0]) != size:
                    frame = frame[: size[1], : size[0]]
                # Real time: repeat the previous frame over short gaps, skip long ones
                due = int((info["t"] - t0) * fps)
                if last is not None and due > written:
                    repeat = min(due - written, int(MAX_REPEAT_SEC * fps) - 1)
                    for _ in range(repeat):
                        writer.write(last)
                    written += repeat
                    if due > written:  # the skipped part of a long gap
                        t0 += (due - written) / fps
                writer.write(frame)
                last = frame
                record = {k: v for k, v in info.items()}
                record["video_t"] = round(written / fps, 3)
                frames_file.write(json.dumps(record, separators=(",", ":")) + "\n")
                written += 1
                self._set(frames_written=written, t0=t0)
        except Exception as exc:
            self._set(error=str(exc))
            self.log("warn", f"Detection video stopped: {exc}")
            # keep taking frames so the ROS side never blocks
            while q.get() is not None:
                pass
        finally:
            if writer is not None:
                writer.release()
            if frames_file is not None:
                frames_file.close()
            self._finish(run_dir, path, written, fps)

    def _set(self, **values) -> None:
        with self._lock:
            self._stats.update(values)

    def _finish(self, run_dir: Path, path: Optional[Path], written: int, fps: float) -> None:
        with self._lock:
            stats = dict(self._stats)
        if path is None:
            self.log("warn", "No detection video: no YOLO frames arrived on /vision/debug_image")
            return
        size_mb = path.stat().st_size / 1e6 if path.exists() else 0.0
        info = {"file": path.name, "codec": stats.get("codec"), "mime": stats.get("mime"),
                "browser": stats.get("browser"), "fps": fps, "frames": written,
                "duration_sec": round(written / fps, 1), "t0": stats.get("t0"),
                "source_frames": stats.get("frames_in"), "dropped": stats.get("dropped"),
                "size_mb": round(size_mb, 1), "error": stats.get("error")}
        with open(run_dir / INFO_FILE, "w", encoding="utf-8") as f:
            json.dump(info, f, indent=1)
        self.log("video", f"Detection video saved: {path.name}, {info['duration_sec']} s, {size_mb:.1f} MB")
