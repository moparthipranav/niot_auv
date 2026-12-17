"""Runs on the mission Jetson: launches the nodes, counts down to the start, records the run.

Everything here keeps working when the laptop's connection drops, as it does underwater:
the countdown, the mission, the recording and the automatic stop all run on the Jetson.
"""
import json
import math
import os
import re
import shutil
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import yaml

from . import analysis, config_tools, video

RUN_ID = re.compile(r"\d{8}-\d{6}_[A-Za-z0-9_\-]+")
PROFILE_NAME = re.compile(r"[A-Za-z0-9_\-]{1,64}")
RUN_FILES = ("run.json", "summary.json", "mission_config.yaml", "guidance_params.yaml",
             "telemetry.jsonl", "launch.log", video.FRAMES_FILE, video.INFO_FILE) + video.VIDEO_NAMES
FRESH_SEC = 1.0  # live data older than this counts as missing
ZERO_CONFIRM_SEC = 3.0  # wait this long for the Pi to report (0, 0) after Zero position
ZERO_TOLERANCE_M = 0.2
STOP_WAIT_SEC = (20.0, 5.0)  # after SIGINT, then after SIGTERM, before SIGKILL


class ControllerError(Exception):
    def __init__(self, message: str, details: Optional[dict] = None, status: int = 400) -> None:
        super().__init__(message)
        self.details = details or {}
        self.status = status


def _write_json(path: Path, data) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(data, indent=2))
    tmp.replace(path)


def tcp_reachable(host: str, port: int, timeout: float = 0.8) -> Optional[str]:
    """None if a TCP connection opens, otherwise the reason it did not."""
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return None
    except (OSError, ValueError) as exc:
        return str(exc) or type(exc).__name__


class MissionController:
    def __init__(self, node, data_dir: Path, defaults: Callable[[], dict],
                 popen=subprocess.Popen, reachable=tcp_reachable) -> None:
        self.node = node
        self.data_dir = Path(data_dir)
        self.runs_dir = self.data_dir / "runs"
        self.profiles_dir = self.data_dir / "profiles"
        self.runs_dir.mkdir(parents=True, exist_ok=True)
        self.profiles_dir.mkdir(parents=True, exist_ok=True)
        self._defaults = defaults
        self._popen = popen
        self._reachable = reachable
        self._lock = threading.RLock()
        self._proc = None
        self._bag = None
        self._log_file = None
        self._run: Optional[dict] = None  # meta of the run being recorded
        self._run_dir: Optional[Path] = None
        self._countdown: Optional[dict] = None
        self._stopping = False
        self._end_seen_mono: Optional[float] = None
        self._log_tail = deque(maxlen=400)
        self._log_pos = 0
        self._yolo = {"checked": 0.0, "error": "not checked"}
        threading.Thread(target=self._watch, daemon=True).start()

    # ---------------- configuration ----------------
    def defaults(self) -> dict:
        return self._defaults()

    def check_config(self, payload: dict) -> dict:
        return self._checked(payload)[3]

    def hardware_checks(self, payload: dict) -> List[dict]:
        """Checks that need no nodes running: devices, the YOLO server, disk space."""
        mission, _, launch = self._split(payload)
        checks = []
        port = str(launch.get("serial_port", ""))
        checks.append(self._check("serial", "Pi UART device",
                                  "ok" if os.path.exists(port) else "fail",
                                  port if os.path.exists(port) else f"{port} not found"))
        for name, path in config_tools.required_camera_paths(mission, launch).items():
            found = config_tools.camera_exists(path)
            checks.append(self._check(f"camera_{name}", f"{name.capitalize()} camera",
                                      "ok" if found else "fail", path if found else f"{path} not found"))
        if launch.get("use_remote_yolo"):
            host, port = str(launch.get("inference_host", "")), launch.get("inference_port", 8765)
            error = self._reachable(host, port)
            checks.append(self._check("yolo", "YOLO server", "ok" if error is None else "fail",
                                      f"{host}:{port}" + ("" if error is None else f": {error}")))
        free_gb = shutil.disk_usage(self.data_dir).free / 1e9
        checks.append(self._check("disk", "Free disk space", "ok" if free_gb > 1.0 else "warn",
                                  f"{free_gb:.1f} GB"))
        if launch.get("record_video"):
            level, detail = video.writer_check()
            checks.append(self._check("video", "Detection video", level, detail))
        return checks

    def _typed(self, payload: dict):
        """Mission config, guidance and launch settings with the installed files' number types,
        plus the values whose type could not be fixed."""
        launch = dict(config_tools.DEFAULT_LAUNCH)
        launch.update(payload.get("launch") or {})
        launch, _ = config_tools.match_types(launch, config_tools.DEFAULT_LAUNCH)
        defaults = self._defaults()
        mission, problems = config_tools.match_types(payload.get("mission_config") or {}, defaults["mission_config"])
        guidance, _ = config_tools.match_types(payload.get("guidance") or {}, defaults["guidance"], problems=problems)
        return mission, guidance, launch, problems

    def _split(self, payload: dict):
        return self._typed(payload)[:3]

    def _checked(self, payload: dict):
        mission, guidance, launch, problems = self._typed(payload)
        result = config_tools.validate(mission, guidance, launch)
        result["errors"] = problems + result["errors"]
        return mission, guidance, launch, result

    @staticmethod
    def _check(check_id: str, label: str, level: str, detail: str = "") -> dict:
        return {"id": check_id, "label": label, "level": level, "detail": detail}

    # ---------------- profiles ----------------
    def list_profiles(self) -> List[dict]:
        profiles = []
        for path in sorted(self.profiles_dir.glob("*.json")):
            try:
                saved = json.loads(path.read_text()).get("saved_at")
            except ValueError:
                saved = None
            profiles.append({"name": path.stem, "saved_at": saved})
        return profiles

    def _profile_path(self, name: str) -> Path:
        if not PROFILE_NAME.fullmatch(name or ""):
            raise ControllerError("Profile names may use letters, digits, _ and - (at most 64)")
        return self.profiles_dir / f"{name}.json"

    def get_profile(self, name: str) -> dict:
        path = self._profile_path(name)
        if not path.exists():
            raise ControllerError(f"No profile '{name}'", status=404)
        return json.loads(path.read_text())

    def save_profile(self, name: str, payload: dict) -> dict:
        mission, guidance, launch = self._split(payload)
        data = {"mission_config": mission, "guidance": guidance, "launch": launch, "saved_at": time.time()}
        _write_json(self._profile_path(name), data)
        return {"name": name, "saved_at": data["saved_at"]}

    def delete_profile(self, name: str) -> None:
        path = self._profile_path(name)
        if path.exists():
            path.unlink()

    # ---------------- launching and stopping ----------------
    def running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    def launch(self, payload: dict) -> dict:
        mission, guidance, launch, result = self._checked(payload)
        if result["errors"]:
            raise ControllerError("The configuration has errors", result)
        with self._lock:
            if self.running() or self._stopping:
                raise ControllerError("Nodes are already running: stop them first", status=409)
            name = "task_" + launch["objective_id"] if launch["mode"] == "task" else "full"
            run_id = time.strftime("%Y%m%d-%H%M%S") + "_" + re.sub(r"[^A-Za-z0-9_\-]", "", name)
            run_dir = self.runs_dir / run_id
            run_dir.mkdir(parents=True)
            mission_path = run_dir / "mission_config.yaml"
            guidance_path = run_dir / "guidance_params.yaml"
            mission_path.write_text(yaml.safe_dump(config_tools.prepare_mission_config(mission), sort_keys=False))
            guidance_path.write_text(yaml.safe_dump(guidance, sort_keys=False))
            cmd = config_tools.launch_command(launch, mission_path, guidance_path)
            meta = {
                "run_id": run_id,
                "started_at": time.time(),
                "ended_at": None,
                "exit_code": None,
                "profile": payload.get("profile_name", ""),
                "notes": str(payload.get("notes", ""))[:2000],
                "launch": launch,
                "arena": config_tools.arena_bounds(mission),
                # Not in the planner's file; kept so Results can draw the pool
                "pool_layout": config_tools.planner_section(mission).get("pool_layout"),
                "command": cmd,
                "warnings": result["warnings"],
                "start_command_at": None,
                "abort_command_at": None,
            }
            _write_json(run_dir / "run.json", meta)
            self.node.recorder.open(run_dir / "telemetry.jsonl")
            self.node.reset_track()
            self._log_file = open(run_dir / "launch.log", "ab")
            env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
            try:
                self._proc = self._popen(cmd, stdout=self._log_file, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, cwd=str(run_dir), env=env,
                                         start_new_session=True)
            except OSError as exc:
                self.node.recorder.close()
                self._log_file.close()
                raise ControllerError(f"Could not start ros2 launch: {exc}", status=500)
            if launch.get("record_bag"):
                try:
                    self._bag = self._popen(config_tools.bag_command(run_dir), stdout=self._log_file,
                                            stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                            cwd=str(run_dir), env=env, start_new_session=True)
                except OSError as exc:
                    self._event("warn", f"rosbag not started: {exc}")
            if launch.get("record_video"):
                self._start_video(run_dir, float(launch.get("video_fps") or 10.0))
            self._run, self._run_dir = meta, run_dir
            self._countdown = None
            self._end_seen_mono = None
            self._log_tail.clear()
            self._log_pos = 0
            self._event("launch", "Nodes launched: " + " ".join(cmd[2:4]))
            return meta

    def _video(self):
        return getattr(self.node, "video", None)

    def _start_video(self, run_dir: Path, fps: float) -> None:
        recorder = self._video()
        if recorder is None:
            return
        recorder.log = self._event
        try:
            self.node.start_video(run_dir, fps)
        except Exception as exc:
            self._event("warn", f"Detection video not started: {exc}")

    def _event(self, kind: str, text: str) -> None:
        self.node.recorder.write("event", {"kind": kind, "text": text}, force=True)

    def _save_meta(self) -> None:
        if self._run is not None and self._run_dir is not None:
            _write_json(self._run_dir / "run.json", self._run)

    def _position(self) -> Optional[Tuple[float, float]]:
        odom = self.node.live().get("odom")
        if odom is None or odom["age"] > FRESH_SEC:
            return None
        return float(odom["data"]["x"]), float(odom["data"]["y"])

    def _position_problem(self) -> Optional[Tuple[str, str]]:
        position = self._position()
        if position is None or self._run is None:
            return None
        return config_tools.position_problem(self._run.get("arena"), *position)

    def zero_position(self) -> None:
        """Make where the AUV is now (0, 0), facing +x. Only before the mission starts."""
        with self._lock:
            if not self.running():
                raise ControllerError("Launch the nodes first", status=409)
            status = (self.node.live().get("status") or {}).get("data") or {}
            if status.get("mission_started") or (self._run and self._run.get("start_command_at")):
                raise ControllerError("The mission has started: the position can no longer be zeroed", status=409)
            self._event("zero", "Zero position sent to the Pi")
        self.node.reset_origin()

    def start(self, delay_sec: float, zero_position: bool = True) -> dict:
        delay_sec = max(0.0, min(float(delay_sec), 600.0))
        with self._lock:
            if not self.running():
                raise ControllerError("Launch the nodes first", status=409)
            if self._run and self._run.get("start_command_at"):
                raise ControllerError("The start was already sent", status=409)
            if self._countdown is not None:
                raise ControllerError("A countdown is already running", status=409)
            problem = None if zero_position else self._position_problem()
            if problem and problem[0] == "fail":
                raise ControllerError("Not started: the mission would abort at once. " + problem[1], status=409)
            cancel = threading.Event()
            start_at = time.time() + delay_sec
            self._countdown = {"start_at": start_at, "cancel": cancel, "zero": bool(zero_position)}
            self._event("countdown", f"Start countdown: {delay_sec:.0f} s"
                        + (", then zero the position" if zero_position else ""))
        threading.Thread(target=self._count_down, args=(delay_sec, cancel, bool(zero_position)), daemon=True).start()
        return {"start_at": start_at}  # the countdown may already be over with no delay

    def _zero_before_start(self, cancel: threading.Event) -> bool:
        """Zero the position and wait until the Pi reports it. False: do not start."""
        self._event("zero", "Zero position sent to the Pi at the end of the countdown")
        self.node.reset_origin()
        deadline = time.monotonic() + ZERO_CONFIRM_SEC
        while time.monotonic() < deadline:
            if cancel.wait(0.1):
                return False
            position = self._position()
            if position is not None and math.hypot(*position) < ZERO_TOLERANCE_M:
                self._event("zero", "The Pi reports position (0, 0)")
                return True
        position = self._position()
        problem = None if position is None else config_tools.position_problem((self._run or {}).get("arena"), *position)
        if problem and problem[0] == "fail":
            self._event("error", "Start cancelled: the Pi did not zero the position (is its daemon up to "
                        "date?) and " + problem[1])
            return False
        self._event("warn", "The Pi did not confirm the zero position; starting anyway")
        return True

    def _count_down(self, delay_sec: float, cancel: threading.Event, zero_position: bool = False) -> None:
        if cancel.wait(delay_sec):
            return
        if zero_position and not self._zero_before_start(cancel):
            with self._lock:
                if self._countdown is not None and self._countdown["cancel"] is cancel:
                    self._countdown = None
            return
        with self._lock:
            if self._countdown is None or self._countdown["cancel"] is not cancel or not self.running():
                return
            self._countdown = None
            if self._run is not None:
                self._run["start_command_at"] = time.time()
                self._save_meta()
            self._event("start", "Start command sent")
        # Repeat until the planner confirms, in case one message is lost
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and self.running():
            self.node.send_command("start")
            status = (self.node.live().get("status") or {}).get("data") or {}
            if status.get("start_requested"):
                return
            time.sleep(1.0)

    def cancel_start(self) -> None:
        with self._lock:
            if self._countdown is not None:
                self._countdown["cancel"].set()
                self._countdown = None
                self._event("countdown", "Start countdown cancelled")

    def abort(self) -> None:
        """Emergency surface under control. Works whether or not the UI launched the nodes."""
        self.cancel_start()
        with self._lock:
            if self._run is not None and not self._run.get("abort_command_at"):
                self._run["abort_command_at"] = time.time()
                self._save_meta()
            self._event("abort", "Abort command sent by the operator")
        threading.Thread(target=self._send_until, args=("abort", "abort_reason"), daemon=True).start()

    def _send_until(self, command: str, status_key: str) -> None:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            self.node.send_command(command)
            status = (self.node.live().get("status") or {}).get("data") or {}
            if status.get(status_key):
                return
            time.sleep(0.5)

    def stop(self) -> None:
        with self._lock:
            if self._stopping or not (self.running() or (self._bag is not None and self._bag.poll() is None)):
                return
            self._stopping = True
            self.cancel_start()
            self._event("stop", "Stopping the nodes")
        threading.Thread(target=self._stop_processes, daemon=True).start()

    def _stop_processes(self) -> None:
        try:
            for proc in (self._proc, self._bag):
                if proc is None or proc.poll() is not None:
                    continue
                for sig, wait in ((signal.SIGINT, STOP_WAIT_SEC[0]), (signal.SIGTERM, STOP_WAIT_SEC[1]),
                                  (signal.SIGKILL, 5.0)):
                    try:
                        if sig == signal.SIGINT:
                            # Only to ros2 launch: it passes Ctrl+C on to each node. Sent to the whole
                            # group, every node got it twice and the second one broke its clean-up
                            # (including the bridge telling the Pi to close the gripper and disable).
                            os.kill(proc.pid, sig)
                        else:
                            os.killpg(proc.pid, sig)
                    except (ProcessLookupError, PermissionError):
                        break
                    try:
                        proc.wait(timeout=wait)
                        break
                    except subprocess.TimeoutExpired:
                        continue
        finally:
            with self._lock:
                self._stopping = False

    def _watch(self) -> None:
        """Finish the run when the nodes exit; stop them a while after the mission ends."""
        while True:
            time.sleep(0.5)
            try:
                self._watch_once()
            except Exception as exc:  # keep watching whatever happens
                try:
                    self.node.get_logger().error(f"mission control watcher: {exc}")
                except Exception:
                    pass

    def _watch_once(self) -> None:
        self._read_log()
        with self._lock:
            if self._run is None:
                return
            proc_done = self._proc is not None and self._proc.poll() is not None
            if proc_done:
                if self._bag is not None and self._bag.poll() is None and not self._stopping:
                    self._stopping = True
                    threading.Thread(target=self._stop_processes, daemon=True).start()
                    return
                if self._bag is not None and self._bag.poll() is None:
                    return
                self._finish(self._proc.returncode)
                return
            status = (self.node.live().get("status") or {}).get("data") or {}
            auto_stop = float(self._run["launch"].get("auto_stop_after_sec") or 0.0)
            if status.get("active_stage") in analysis.END_STAGES or status.get("active_stage") == "ABORTED_BEFORE_START":
                if self._end_seen_mono is None:
                    self._end_seen_mono = time.monotonic()
                    self._event("end", f"Mission ended: {status.get('active_stage')}")
                if auto_stop > 0 and time.monotonic() - self._end_seen_mono >= auto_stop and not self._stopping:
                    self._event("stop", f"Automatic stop {auto_stop:.0f} s after the mission ended")
                    self.stop()

    def _finish(self, exit_code) -> None:
        self._read_log()
        self._event("exit", f"Nodes exited (code {exit_code})")
        recorder = self._video()
        if recorder is not None and recorder.active:
            try:
                self.node.stop_video()
            except Exception as exc:
                self._event("warn", f"Detection video not closed cleanly: {exc}")
        self.node.recorder.close()
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None
        self._run["ended_at"] = time.time()
        self._run["exit_code"] = exit_code
        self._save_meta()
        run_dir = self._run_dir
        try:
            summary = self._summarize(run_dir, self._run)
            _write_json(run_dir / "summary.json", summary)
        except Exception as exc:
            self.node.get_logger().error(f"Could not summarise run {run_dir.name}: {exc}")
        self._proc = self._bag = None
        self._run = self._run_dir = None
        self._countdown = None

    def _read_log(self) -> None:
        with self._lock:
            if self._run_dir is None:
                return
            path = self._run_dir / "launch.log"
            try:
                with open(path, "rb") as f:
                    f.seek(self._log_pos)
                    chunk = f.read(256 * 1024)
                    self._log_pos += len(chunk)
            except OSError:
                return
            for line in chunk.decode("utf-8", errors="replace").splitlines():
                self._log_tail.append(line)

    # ---------------- live state ----------------
    def state(self) -> dict:
        live = self.node.live()
        with self._lock:
            run = self._run
            countdown = None
            if self._countdown is not None:
                countdown = {"start_at": self._countdown["start_at"],
                             "remaining_sec": round(max(0.0, self._countdown["start_at"] - time.time()), 1)}
            state = {
                "server_time": time.time(),
                "process": {
                    "running": self.running(),
                    "stopping": self._stopping,
                    "pid": self._proc.pid if self._proc is not None else None,
                },
                "run": dict(run) if run else None,
                "countdown": countdown,
                "live": live,
                "video": self._video().status() if self._video() is not None else None,
                "log_tail": list(self._log_tail)[-150:],
            }
        state["preflight"] = self.preflight(live, run)  # outside the lock: it may open a socket
        return state

    def preflight(self, live: Optional[dict] = None, run: Optional[dict] = None) -> List[dict]:
        live = self.node.live() if live is None else live
        launch = (run or {}).get("launch") or {}
        checks = []

        def fresh(topic):
            entry = live.get(topic)
            return entry is not None and entry["age"] <= FRESH_SEC, entry

        checks.append(self._check("nodes", "Nodes launched", "ok" if self.running() else "fail",
                                  "running" if self.running() else "press Launch"))
        ok, control = fresh("control")
        if not ok:
            checks.append(self._check("pi", "Pi telemetry (UART)", "fail",
                                      "nothing from the Pi: is pi4_control_daemon.py running?"
                                      if control is None else f"last {control['age']:.0f} s ago"))
        else:
            data = control["data"]
            checks.append(self._check("pi", "Pi telemetry (UART)", "ok", data.get("status_msg", "")))
            checks.append(self._check("armed", "ESCs armed", "warn" if data.get("status_msg") == "Arming" else "ok",
                                      "arming…" if data.get("status_msg") == "Arming" else "armed"))
            checks.append(self._check("fault", "No Pi fault", "fail" if data.get("fault") else "ok",
                                      data.get("status_msg", "") if data.get("fault") else ""))
        ok, odom = fresh("odom")
        status_entry = live.get("status")
        started = bool(status_entry and status_entry["data"].get("mission_started"))
        if not ok:
            checks.append(self._check("odom", "Odometry", "fail",
                                      "none: see the Pi's [TX->JETSON] line for the missing sensor"
                                      if odom is None else f"last {odom['age']:.0f} s ago"))
        else:
            x, y, z = odom["data"]["x"], odom["data"]["y"], odom["data"]["z"]
            checks.append(self._check("odom", "Odometry", "ok", f"x {x:.2f}  y {y:.2f}  depth {z:.2f} m"))
            checks.append(self._check("surface", "At the surface", "ok" if z < 0.3 else "warn", f"depth {z:.2f} m"))
            if not started and (run or {}).get("arena"):
                problem = config_tools.position_problem(run["arena"], x, y)
                if problem is None:
                    checks.append(self._check("position", "Inside the abort boundary", "ok", f"x {x:.2f}  y {y:.2f}"))
                else:
                    level = problem[0]
                    if self._countdown is not None and self._countdown.get("zero"):
                        level = "info"  # zeroed when the countdown ends
                    checks.append(self._check("position", "Inside the abort boundary", level, problem[1]))
        dvl = live.get("dvl")
        if dvl is not None:
            checks.append(self._check("dvl", "DVL bottom lock", "ok" if dvl["data"] else "warn",
                                      "locked" if dvl["data"] else "no lock yet (often fine at the surface)"))
        ok, status = fresh("status")
        if not ok:
            checks.append(self._check("planner", "Mission planner", "fail" if self.running() else "info",
                                      "no /mission/status" if status is None else f"last {status['age']:.0f} s ago"))
        else:
            stage = status["data"].get("active_stage", "")
            checks.append(self._check("planner", "Mission planner", "ok", stage))
            if not status["data"].get("mission_started"):
                ready = stage == "WAIT_START_COMMAND"
                checks.append(self._check("ready", "Ready for Start", "ok" if ready else "warn",
                                          "waiting for your Start" if ready else f"planner is in {stage}"))
        if launch.get("use_remote_yolo"):
            now = time.monotonic()
            if now - self._yolo["checked"] > 3.0:
                self._yolo = {"checked": now,
                              "error": self._reachable(str(launch.get("inference_host")), launch.get("inference_port", 8765))}
            error = self._yolo["error"]
            checks.append(self._check("yolo", "YOLO server", "ok" if error is None else "fail",
                                      f"{launch.get('inference_host')}:{launch.get('inference_port')}"
                                      + ("" if error is None else f": {error}")))
        targets = live.get("targets")
        checks.append(self._check("vision", "Vision results", "ok" if targets and targets["age"] < 3.0 else "info",
                                  f"last {targets['age']:.1f} s ago" if targets else "none yet"))
        return checks

    def track(self, since: float = 0.0) -> List[tuple]:
        return [p for p in list(self.node.track) if p[0] > since]

    # ---------------- results ----------------
    def _run_path(self, run_id: str) -> Path:
        if not RUN_ID.fullmatch(run_id or ""):
            raise ControllerError("Bad run id", status=404)
        path = self.runs_dir / run_id
        if not path.is_dir():
            raise ControllerError(f"No run '{run_id}'", status=404)
        return path

    def _summarize(self, run_dir: Path, meta: dict) -> dict:
        records = analysis.read_records(run_dir / "telemetry.jsonl")
        return analysis.summarize(records, run_dir / "launch.log", meta)

    def list_runs(self) -> List[dict]:
        runs = []
        current = self._run["run_id"] if self._run else None
        for path in sorted(self.runs_dir.iterdir(), reverse=True):
            if not path.is_dir() or not RUN_ID.fullmatch(path.name):
                continue
            try:
                meta = json.loads((path / "run.json").read_text())
            except (OSError, ValueError):
                continue
            entry = {"run_id": path.name, "started_at": meta.get("started_at"), "ended_at": meta.get("ended_at"),
                     "mode": meta.get("launch", {}).get("mode"), "objective_id": meta.get("launch", {}).get("objective_id"),
                     "profile": meta.get("profile"), "notes": meta.get("notes", ""), "live": path.name == current,
                     "video": (path / video.INFO_FILE).exists()}
            summary_path = path / "summary.json"
            if summary_path.exists():
                try:
                    summary = json.loads(summary_path.read_text())
                    entry["verdict"] = summary.get("verdict")
                    entry["mission_duration_sec"] = summary.get("mission_duration_sec")
                except ValueError:
                    pass
            runs.append(entry)
        return runs

    def get_run(self, run_id: str) -> dict:
        path = self._run_path(run_id)
        meta = json.loads((path / "run.json").read_text())
        summary_path = path / "summary.json"
        live = self._run is not None and self._run["run_id"] == run_id
        if summary_path.exists() and not live:
            summary = json.loads(summary_path.read_text())
        else:
            summary = self._summarize(path, meta)
        summary["meta"] = meta
        summary["live"] = live
        summary["video"] = None
        info_path = path / video.INFO_FILE
        if info_path.exists():
            try:
                info = json.loads(info_path.read_text())
                if (path / str(info.get("file", ""))).exists():
                    summary["video"] = info
            except ValueError:
                pass
        return summary

    def run_config(self, run_id: str) -> dict:
        path = self._run_path(run_id)
        meta = json.loads((path / "run.json").read_text())
        mission = config_tools.load_yaml(path / "mission_config.yaml")
        if meta.get("pool_layout") and isinstance(mission.get("bt_mission_planner", {}).get("ros__parameters"), dict):
            mission["bt_mission_planner"]["ros__parameters"]["pool_layout"] = meta["pool_layout"]
        return {"mission_config": mission,
                "guidance": config_tools.load_yaml(path / "guidance_params.yaml"),
                "launch": meta.get("launch", {})}

    def run_file(self, run_id: str, name: str) -> Path:
        path = self._run_path(run_id)
        if name not in RUN_FILES or not (path / name).exists():
            raise ControllerError(f"No file '{name}' in this run", status=404)
        return path / name

    def update_notes(self, run_id: str, notes: str) -> None:
        path = self._run_path(run_id)
        with self._lock:
            if self._run is not None and self._run["run_id"] == run_id:
                self._run["notes"] = notes[:2000]
                self._save_meta()
                return
        meta = json.loads((path / "run.json").read_text())
        meta["notes"] = notes[:2000]
        _write_json(path / "run.json", meta)

    def delete_run(self, run_id: str) -> None:
        path = self._run_path(run_id)
        if self._run is not None and self._run["run_id"] == run_id:
            raise ControllerError("This run is still being recorded", status=409)
        shutil.rmtree(path)
