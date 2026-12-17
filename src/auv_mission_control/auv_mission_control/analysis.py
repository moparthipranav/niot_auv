"""Turn a recorded run (telemetry.jsonl) into the results page: verdict, stages, plots, events."""
import json
import math
import re
from pathlib import Path
from typing import Dict, Iterable, List, Optional

END_STAGES = ("MISSION_COMPLETE", "SAFETY_SURFACE_COMPLETE")
WAIT_STAGES = ("INIT", "WAIT_SYSTEM_HEALTH", "WAIT_CONTROL_STATUS", "WAIT_ARMING", "WAIT_START_COMMAND")
MAX_POINTS = 1500
SHUTDOWN_MARK = "user interrupted with ctrl-c"
LOG_PROBLEM = re.compile(r"\[(ERROR|WARN|FATAL)\]|Traceback|Error:|process has died")


def read_records(path: Path) -> List[dict]:
    """Records in time order; a line cut off by a power loss is skipped."""
    records = []
    if not path.exists():
        return records
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            try:
                record = json.loads(line)
            except ValueError:
                continue
            if isinstance(record, dict) and "t" in record and "topic" in record:
                records.append(record)
    records.sort(key=lambda r: r["t"])
    return records


def _thin(points: List[list], limit: int = MAX_POINTS) -> List[list]:
    if len(points) <= limit:
        return points
    step = len(points) / float(limit)
    thinned = [points[int(i * step)] for i in range(limit)]
    thinned[-1] = points[-1]
    return thinned


def _round(value, digits=3):
    return None if value is None else round(float(value), digits)


def problem_lines(log_path: Path, limit: int = 300) -> List[str]:
    """Warnings and errors from the launch log, repeats shown once."""
    if not log_path.exists():
        return []
    seen = set()
    lines = []
    hidden = 0
    stopping = False
    with open(log_path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.rstrip()
            if SHUTDOWN_MARK in line:
                stopping = True  # nodes print KeyboardInterrupt tracebacks when stopped: not problems
                continue
            if not LOG_PROBLEM.search(line):
                continue
            if stopping:
                hidden += 1
                continue
            key = re.sub(r"\[\d+(\.\d+)?\]", "", line)  # ignore timestamps when de-duplicating
            if key in seen:
                continue
            seen.add(key)
            lines.append(line)
            if len(lines) >= limit:
                break
    if hidden:
        lines.append(f"({hidden} messages printed while the nodes were being stopped are not shown)")
    return lines


def verdict(final_stage: str, abort_reason: str, mission_started: bool, objectives: List[dict]) -> Dict[str, str]:
    if not mission_started:
        if abort_reason:
            return {"level": "fail", "text": f"Aborted before the start ({abort_reason})"}
        return {"level": "warn", "text": f"Mission never started (last stage {final_stage or 'none'})"}
    if abort_reason:
        surfaced = final_stage == "SAFETY_SURFACE_COMPLETE"
        return {"level": "fail",
                "text": f"Aborted: {abort_reason}" + ("; safety surface completed" if surfaced else "")}
    if final_stage == "MISSION_COMPLETE":
        done = sum(1 for o in objectives if o.get("result") == "SUCCESS")
        level = "ok" if done == len(objectives) else "warn"
        return {"level": level, "text": f"Mission complete: {done} of {len(objectives)} objectives succeeded"}
    if final_stage == "SAFETY_SURFACE_COMPLETE":
        return {"level": "fail", "text": "A mission step failed: safety surface completed (see the log)"}
    return {"level": "warn", "text": f"Stopped during {final_stage or 'unknown stage'}"}


def summarize(records: Iterable[dict], log_path: Optional[Path] = None, meta: Optional[dict] = None) -> dict:
    records = list(records)
    meta = meta or {}
    t0 = records[0]["t"] if records else meta.get("started_at", 0.0)
    t_end = records[-1]["t"] if records else t0

    def rel(t):
        return round(t - t0, 2)

    stages: List[dict] = []
    events: List[dict] = []
    track: List[list] = []
    depth: List[list] = []
    depth_sp: List[list] = []
    yaw: List[list] = []
    altitude: List[list] = []
    pwm: List[list] = []
    surge: List[list] = []
    detections: Dict[str, dict] = {}
    last_status: dict = {}
    mission_start_t = None
    abort_reason = ""
    dvl_locked = None
    dvl_lost_at = None
    dvl_lost_total = 0.0
    dvl_lost_count = 0
    fault = None
    camera = None
    distance = 0.0
    last_xy = None
    max_depth = 0.0
    payload_events = 0

    for record in records:
        t, topic, data = record["t"], record["topic"], record.get("data")
        if topic == "status" and isinstance(data, dict):
            stage = data.get("active_stage", "")
            if not stages or stages[-1]["stage"] != stage:
                if stages:
                    stages[-1]["end"] = rel(t)
                stages.append({"stage": stage, "start": rel(t), "end": rel(t)})
                events.append({"t": rel(t), "kind": "stage", "text": stage})
                if stage.endswith(":PAYLOAD"):
                    payload_events += 1
            if data.get("mission_started") and mission_start_t is None:
                mission_start_t = t
                events.append({"t": rel(t), "kind": "start", "text": "Mission started: thrusters enabled"})
            if data.get("abort_reason") and not abort_reason:
                abort_reason = data["abort_reason"]
                events.append({"t": rel(t), "kind": "abort", "text": f"Abort: {abort_reason}"})
            last_status = data
        elif topic == "odom" and isinstance(data, dict):
            x, y, z = data.get("x", 0.0), data.get("y", 0.0), data.get("z", 0.0)
            track.append([rel(t), _round(x), _round(y), _round(z), _round(data.get("yaw", 0.0))])
            depth.append([rel(t), _round(z)])
            yaw.append([rel(t), _round(math.degrees(data.get("yaw", 0.0)), 1)])
            max_depth = max(max_depth, float(z))
            if last_xy is not None:
                step = math.hypot(x - last_xy[0], y - last_xy[1])
                if step < 2.0:  # ignore jumps such as an odometry reset
                    distance += step
            last_xy = (x, y)
        elif topic == "setpoint" and isinstance(data, dict):
            if data.get("valid"):
                depth_sp.append([rel(t), _round(data.get("z_des"))])
                surge.append([rel(t), _round(data.get("vx_des"))])
        elif topic == "pwm" and isinstance(data, list):
            pwm.append([rel(t), *data])
        elif topic == "altitude" and data is not None:
            altitude.append([rel(t), _round(data)])
        elif topic == "dvl":
            locked = bool(data)
            if dvl_locked is not None and locked != dvl_locked:
                if not locked:
                    dvl_lost_at = t
                    dvl_lost_count += 1
                    events.append({"t": rel(t), "kind": "dvl", "text": "DVL bottom lock lost"})
                else:
                    if dvl_lost_at is not None:
                        dvl_lost_total += t - dvl_lost_at
                    dvl_lost_at = None
                    events.append({"t": rel(t), "kind": "dvl", "text": "DVL bottom lock regained"})
            elif dvl_locked is None and not locked:
                dvl_lost_at = t
            dvl_locked = locked
        elif topic == "control" and isinstance(data, dict):
            is_fault = bool(data.get("fault"))
            if fault is not None and is_fault != fault:
                text = f"Pi fault: {data.get('status_msg', '')}" if is_fault else "Pi fault cleared"
                events.append({"t": rel(t), "kind": "fault" if is_fault else "info", "text": text})
            fault = is_fault
        elif topic == "camera":
            if data != camera:
                events.append({"t": rel(t), "kind": "camera", "text": f"YOLO camera: {data}"})
            camera = data
        elif topic == "detections" and isinstance(data, list):
            for det in data:
                name = det.get("class", "?")
                entry = detections.setdefault(
                    name, {"class": name, "frames": 0, "max_conf": 0.0, "first_t": rel(t), "last_t": rel(t), "cameras": []})
                entry["frames"] += 1
                entry["max_conf"] = max(entry["max_conf"], round(float(det.get("conf", 0.0)), 3))
                entry["last_t"] = rel(t)
                cam = det.get("camera")
                if cam and cam not in entry["cameras"]:
                    entry["cameras"].append(cam)
        elif topic == "event" and isinstance(data, dict):
            events.append({"t": rel(t), "kind": data.get("kind", "info"), "text": data.get("text", "")})

    if stages:
        stages[-1]["end"] = rel(t_end)
    for stage in stages:
        stage["duration"] = round(stage["end"] - stage["start"], 2)
    if dvl_lost_at is not None and mission_start_t is not None:
        dvl_lost_total += t_end - max(dvl_lost_at, mission_start_t)

    objectives = [dict(o) for o in last_status.get("objectives", []) or []]
    for obj in objectives:
        prefix = f"{obj.get('id')}:"
        own = [s for s in stages if s["stage"].startswith(prefix)]
        obj["time_sec"] = round(sum(s["duration"] for s in own), 1)
        obj["stages"] = list(dict.fromkeys(s["stage"][len(prefix):] for s in own))
        obj["started_at"] = own[0]["start"] if own else None

    final_stage = last_status.get("active_stage", "")
    mission_end_t = None
    for stage in stages:
        if stage["stage"] in END_STAGES:
            mission_end_t = stage["start"]
            break

    return {
        "run_id": meta.get("run_id", ""),
        "meta": meta,
        "verdict": verdict(final_stage, abort_reason, mission_start_t is not None, objectives),
        "final_stage": final_stage,
        "abort_reason": abort_reason,
        "octagon_confirmed": bool(last_status.get("octagon_confirmed")),
        "t0": t0,  # wall time of plot time 0
        "recorded_sec": round(t_end - t0, 1),
        "mission_start": rel(mission_start_t) if mission_start_t is not None else None,
        "mission_duration_sec": (round(mission_end_t - rel(mission_start_t), 1)
                                 if mission_start_t is not None and mission_end_t is not None
                                 else (round(t_end - mission_start_t, 1) if mission_start_t is not None else None)),
        "max_depth_m": round(max_depth, 2),
        "distance_m": round(distance, 1),
        "dvl_lost_count": dvl_lost_count,
        "dvl_lost_sec": round(dvl_lost_total, 1),
        "payload_actions": payload_events,
        "objectives": objectives,
        "stages": stages,
        "events": events,
        "detections": sorted(detections.values(), key=lambda d: -d["frames"]),
        "series": {
            "track": _thin(track),
            "depth": _thin(depth),
            "depth_setpoint": _thin(depth_sp),
            "yaw_deg": _thin(yaw),
            "altitude": _thin(altitude),
            "pwm": _thin(pwm),
            "surge_setpoint": _thin(surge),
        },
        "log_problems": problem_lines(log_path) if log_path else [],
    }
