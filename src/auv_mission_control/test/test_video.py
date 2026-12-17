"""The detection video recorder: real-time frames, the data file, and codec fallback."""
import json

import numpy as np
import pytest

from auv_mission_control import video

BASE = 1_800_000_000.0


def info(t, **extra):
    data = {"t": BASE + t, "run_t": t, "stage": "marker_bin_drop:SERVO_BIN", "camera": "bottom",
            "detections": [{"class": "bin", "conf": 0.91, "camera": "bottom", "u": 350.0, "v": 200.0,
                            "x": 0.0, "y": 0.0, "z": 0.0, "err_u": 30.0, "err_v": -40.0, "area": 22000,
                            "w": 150, "h": 146}],
            "setpoint": {"valid": True, "mode": "VISUAL_SERVO", "vx_des": 0.12, "vy_des": -0.05,
                         "z_des": 0.2, "yaw_des": 0.05, "yaw_rate_des": 0.0},
            "pwm": [1550, 1460, 1580, 1580, 1560, 1555], "gripper": 1500,
            "odom": {"x": 1.6, "y": -0.04, "z": 0.21, "yaw": 0.05, "vx": 0.1, "vy": 0.0, "vz": 0.0},
            "altitude": 0.54, "dvl": True, "control": {"enabled": True, "fault": False, "status_msg": "OK"}}
    data.update(extra)
    return data


def frame():
    return np.full((480, 640, 3), 90, dtype=np.uint8)


def records(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def test_frames_are_written_in_real_time_with_their_numbers(tmp_path):
    events = []
    rec = video.VideoRecorder(log=lambda kind, text: events.append((kind, text)))
    rec.start(tmp_path, fps=10)
    for t in (0.0, 0.5, 1.0):
        rec.add(frame(), info(t))
    stats = rec.stop()
    assert stats["frames_in"] == 3 and not rec.active

    meta = json.loads((tmp_path / video.INFO_FILE).read_text())
    assert meta["frames"] == 11  # 1 s at 10 fps, plus the last frame
    assert (tmp_path / meta["file"]).stat().st_size > 0
    assert meta["t0"] == BASE
    lines = records(tmp_path / video.FRAMES_FILE)
    assert [line["video_t"] for line in lines] == [0.0, 0.5, 1.0]
    assert lines[1]["detections"][0]["conf"] == 0.91 and lines[1]["pwm"][1] == 1460
    assert [k for k, _ in events] == ["video", "video"]


def test_a_long_gap_is_skipped_not_filled(tmp_path):
    rec = video.VideoRecorder()
    rec.start(tmp_path, fps=10)
    rec.add(frame(), info(0.0))
    rec.add(frame(), info(60.0))  # YOLO stopped for a minute
    rec.add(frame(), info(60.5))
    rec.stop()
    lines = records(tmp_path / video.FRAMES_FILE)
    # 5 s of the old frame at most, then the video carries on
    assert [line["video_t"] for line in lines] == [0.0, 5.0, 5.5]
    assert lines[1]["t"] - lines[0]["t"] == pytest.approx(60.0)


def test_no_frames_leaves_no_video(tmp_path):
    events = []
    rec = video.VideoRecorder(log=lambda kind, text: events.append((kind, text)))
    rec.start(tmp_path, fps=10)
    rec.stop()
    assert not (tmp_path / video.INFO_FILE).exists()
    assert events and "no YOLO frames" in events[0][1]


def test_panel_copes_with_missing_data():
    out = video.compose(np.zeros((240, 320, 3), dtype=np.uint8), {"t": BASE})
    assert out.shape == (video.MIN_HEIGHT, 320 + video.PANEL_WIDTH, 3)
    text = " ".join(t for t, _ in video.panel_lines({"t": BASE, "pwm": [1500] * 7}))
    assert "none" in text and "T6 1500" in text and "grip 1500" in text


def test_codec_fallback(tmp_path):
    codecs = (("XXXX", "mp4", "video/mp4", True), ("MJPG", "avi", "video/x-msvideo", False))
    writer, path, codec, _, browser = video.open_writer(tmp_path / "v", 10, (64, 48), codecs)
    writer.release()
    assert codec == "MJPG" and path.suffix == ".avi" and browser is False
    assert not (tmp_path / "v.mp4").exists()
