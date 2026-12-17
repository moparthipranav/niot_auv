"""Mission configuration: defaults, checks before launch, and the launch command."""
import copy
import math
import os
import re
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

OBJECTIVE_TYPES = ("BUOY", "GATE", "BIN_DROP", "TORPEDO", "PATH")
CAMERAS = ("front", "bottom")
MODES = ("full", "task")

# Settings for `ros2 launch`. Strings, as on the command line.
DEFAULT_LAUNCH = {
    "mode": "full",  # full: every objective then the octagon; task: one objective, surface in place
    "objective_id": "",
    "skip_transit": False,
    "serial_port": "/dev/ttyTHS1",
    "serial_baud": "460800",
    "use_remote_yolo": True,
    "inference_host": "192.168.20.2",
    "inference_port": "8765",
    "launch_yolo": False,
    "yolo_model_path": "best.pt",
    "launch_vision": True,
    "front_camera": "/dev/auv_front_camera",
    "down_camera": "/dev/auv_down_camera",
    "bin_class": "0",
    "target_marker_class": "1",
    "record_bag": False,
    "record_video": False,  # YOLO's annotated frames + the numbers behind the thrusters, in the run folder
    "video_fps": 10.0,
    "auto_stop_after_sec": 60.0,  # stop the nodes this long after the mission ends; 0 = never
}

LAUNCH_ARGS = (
    "serial_port", "serial_baud", "use_remote_yolo", "inference_host", "inference_port",
    "launch_yolo", "yolo_model_path", "launch_vision", "front_camera", "down_camera",
    "bin_class", "target_marker_class",
)

BAG_TOPICS = (
    "/mission/status", "/odometry/filtered", "/guidance/setpoint", "/control/status",
    "/control/enable", "/thrusters/pwm", "/navigation/dvl_locked", "/navigation/altitude",
    "/vision/targets", "/vision/active_camera", "/mission/command", "/gripper/pwm",
)


def default_paths() -> Dict[str, Path]:
    """The installed mission and guidance YAML files."""
    from ament_index_python.packages import get_package_share_directory

    return {
        "mission_config": Path(get_package_share_directory("auv_mission_planner")) / "mission_config.yaml",
        "guidance": Path(get_package_share_directory("auv_guidance")) / "config" / "guidance_params.yaml",
    }


def load_yaml(path: Path) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def load_defaults(paths: Optional[Dict[str, Path]] = None) -> dict:
    paths = paths or default_paths()
    return {
        "mission_config": load_yaml(paths["mission_config"]),
        "guidance": load_yaml(paths["guidance"]),
        "launch": dict(DEFAULT_LAUNCH),
    }


def planner_section(mission_config: dict) -> dict:
    return (mission_config or {}).get("bt_mission_planner", {}).get("ros__parameters", {}) or {}


def enabled_objectives(mission_config: dict) -> List[dict]:
    return [o for o in planner_section(mission_config).get("objectives", []) or []
            if isinstance(o, dict) and o.get("enabled", True) is not False]


def prepare_mission_config(mission_config: dict) -> dict:
    """The file the planner reads: switched-off objectives removed, UI-only keys dropped."""
    config = copy.deepcopy(mission_config)
    params = planner_section(config)
    params.pop("pool_layout", None)  # only draws the pool on the UI's map
    if "objectives" in params:
        params["objectives"] = [
            {k: v for k, v in o.items() if k != "enabled"}
            for o in enabled_objectives(config)
        ]
    return config


def match_types(value, template, path: str = "", problems: Optional[List[str]] = None):
    """Give numbers the type the installed file uses: the browser sends 30.0 back as 30.

    ROS 2 refuses an integer for a parameter declared as a double (and the other way round),
    so a node would die at start-up. Returns (fixed value, problems that could not be fixed).
    """
    problems = [] if problems is None else problems
    if isinstance(template, dict) and isinstance(value, dict):
        return {k: match_types(v, template.get(k), f"{path}.{k}" if path else k, problems)[0]
                for k, v in value.items()}, problems
    if isinstance(template, list) and isinstance(value, list):
        if template and all(isinstance(t, dict) for t in template):
            # e.g. objectives: use the first entry of the same type as the template
            fixed = []
            for i, item in enumerate(value):
                like = next((t for t in template if isinstance(item, dict) and t.get("type") == item.get("type")),
                            template[0])
                fixed.append(match_types(item, like, f"{path}[{i}]", problems)[0])
            return fixed, problems
        if template and all(isinstance(t, float) for t in template):
            return [float(v) if isinstance(v, int) and not isinstance(v, bool) else v for v in value], problems
        return value, problems
    if isinstance(template, float) and isinstance(value, int) and not isinstance(value, bool):
        return float(value), problems
    if isinstance(template, int) and not isinstance(template, bool) and isinstance(value, float):
        if value.is_integer():
            return int(value), problems
        problems.append(f"{path} must be a whole number")
    return value, problems


START_CLEARANCE_M = 0.15  # the abort boundary should leave this much room around the start point


def arena_bounds(mission_config: dict) -> Optional[Dict[str, float]]:
    """The planner's abort boundary, or None when it is not fully set."""
    arena = planner_section(mission_config).get("arena", {}) or {}
    bounds = {k: _number(arena.get(k)) for k in ("min_x_m", "max_x_m", "min_y_m", "max_y_m")}
    return bounds if all(v is not None for v in bounds.values()) else None


def position_problem(bounds: Optional[Dict[str, float]], x: float, y: float) -> Optional[Tuple[str, str]]:
    """("fail" or "warn", why) when this position would abort the mission at the start."""
    if not bounds:
        return None
    clearance = min(x - bounds["min_x_m"], bounds["max_x_m"] - x, y - bounds["min_y_m"], bounds["max_y_m"] - y)
    if clearance < 0:
        return "fail", (f"x {x:.2f}, y {y:.2f} is outside the abort boundary: put the AUV at the start "
                        "and press Zero position")
    if clearance < START_CLEARANCE_M:
        return "warn", f"x {x:.2f}, y {y:.2f} is only {clearance:.2f} m inside the abort boundary"
    return None


def _number(value) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value) if math.isfinite(value) else None


def validate(mission_config: dict, guidance: dict, launch: dict) -> Dict[str, List[str]]:
    """Problems found before launch. Errors block the launch; warnings do not."""
    errors: List[str] = []
    warnings: List[str] = []
    params = planner_section(mission_config)
    if not params:
        return {"errors": ["Mission config has no bt_mission_planner: ros__parameters: section"],
                "warnings": []}
    mission = params.get("mission", {}) or {}
    arena = params.get("arena", {}) or {}

    total = _number(mission.get("total_timeout_sec"))
    if total is None or total <= 0:
        errors.append("mission.total_timeout_sec must be a positive number")

    bounds = {k: _number(arena.get(k)) for k in ("min_x_m", "max_x_m", "min_y_m", "max_y_m")}
    have_bounds = all(v is not None for v in bounds.values())
    if have_bounds and (bounds["min_x_m"] >= bounds["max_x_m"] or bounds["min_y_m"] >= bounds["max_y_m"]):
        errors.append("arena: each min must be smaller than its max")
        have_bounds = False
    elif not have_bounds:
        warnings.append("arena: min/max x and y are not all set, so the out-of-arena abort is off")
    min_depth = _number(arena.get("safe_min_depth_m"))
    max_depth = _number(arena.get("safe_max_depth_m"))

    def check_point(label: str, wp, depth_required: bool = True) -> None:
        if not isinstance(wp, dict):
            errors.append(f"{label}: waypoint is missing")
            return
        x, y, z = _number(wp.get("x")), _number(wp.get("y")), _number(wp.get("z"))
        if x is None or y is None or (depth_required and z is None):
            errors.append(f"{label}: waypoint needs numeric x, y and z")
            return
        if have_bounds and not (bounds["min_x_m"] <= x <= bounds["max_x_m"]
                                and bounds["min_y_m"] <= y <= bounds["max_y_m"]):
            errors.append(f"{label}: waypoint ({x:g}, {y:g}) is outside the arena, the mission would abort")
        if depth_required and z is not None:
            if max_depth is not None and z > max_depth:
                errors.append(f"{label}: depth {z:g} m is deeper than arena.safe_max_depth_m ({max_depth:g} m)")
            elif min_depth is not None and z < min_depth:
                warnings.append(f"{label}: depth {z:g} m is shallower than arena.safe_min_depth_m ({min_depth:g} m)")

    if have_bounds:
        clearance = min(-bounds["min_x_m"], bounds["max_x_m"], -bounds["min_y_m"], bounds["max_y_m"])
        if clearance < 0:
            errors.append("arena: the start point (0, 0) is outside the abort boundary, the mission would abort at once")
        elif clearance < START_CLEARANCE_M:
            warnings.append(f"arena: the abort boundary is only {clearance:.2f} m from the start point (0, 0); "
                            "a small drift there aborts the mission")
    cruise = _number(mission.get("default_cruise_depth"))
    if cruise is not None and max_depth is not None and cruise > max_depth:
        errors.append(f"mission.default_cruise_depth ({cruise:g} m) is deeper than arena.safe_max_depth_m")
    if "octagon_waypoint" in mission:
        check_point("octagon_waypoint", mission["octagon_waypoint"], depth_required=False)
    octagon_check = mission.get("octagon_check")
    if isinstance(octagon_check, dict) and octagon_check.get("camera", "front") not in CAMERAS:
        errors.append(f"octagon_check.camera must be one of {CAMERAS}")

    objectives = enabled_objectives(mission_config)
    if not objectives:
        errors.append("No objective is switched on")
    seen = set()
    timeouts = 0.0
    for index, obj in enumerate(objectives, start=1):
        obj_id = str(obj.get("id", "")).strip()
        label = f"Objective {index} '{obj_id or '?'}'"
        if not obj_id:
            errors.append(f"Objective {index}: id is empty")
        elif not re.fullmatch(r"[A-Za-z0-9_\-]+", obj_id):
            errors.append(f"{label}: id may only use letters, digits, _ and -")
        elif obj_id in seen:
            errors.append(f"{label}: id is used twice")
        seen.add(obj_id)
        if obj.get("type") not in OBJECTIVE_TYPES:
            errors.append(f"{label}: type must be one of {', '.join(OBJECTIVE_TYPES)}")
        if "camera" in obj and obj["camera"] not in CAMERAS:
            errors.append(f"{label}: camera must be 'front' or 'bottom'")
        timeout = _number(obj.get("timeout_sec", 60.0))
        if timeout is None or timeout <= 0:
            errors.append(f"{label}: timeout_sec must be a positive number")
        else:
            timeouts += timeout
        if obj.get("type") != "PATH" and not obj.get("target_class"):
            warnings.append(f"{label}: no target_class, so the camera search cannot find it")
        payload = obj.get("payload", {}) or {}
        if payload.get("required") and payload.get("action_type", "NONE") == "NONE":
            errors.append(f"{label}: payload.required is true but action_type is NONE")
        check_point(label, obj.get("waypoint"))

    if launch.get("mode", "full") == "full" and total:
        reserve = _number(mission.get("octagon_reserve_fixed_sec")) or 0.0
        if timeouts + reserve > total:
            warnings.append(
                f"Objective timeouts ({timeouts:.0f} s) plus the octagon reserve ({reserve:.0f} s) exceed "
                f"total_timeout_sec ({total:.0f} s): the last objectives may be skipped for time"
            )

    guidance_params = (guidance or {}).get("guidance_servo_server", {}).get("ros__parameters", {}) or {}
    limits = guidance_params.get("velocity_limits", {})
    for key, value in (limits or {}).items():
        number = _number(value)
        if number is None or number <= 0:
            errors.append(f"guidance velocity_limits.{key} must be a positive number")

    # "Slow enough to drop/fire" checks: a typo such as 21.06 turns the check off
    for group in ("drop", "shot"):
        if "max_speed_mps" in (guidance_params.get(group) or {}):
            number = _number(guidance_params[group]["max_speed_mps"])
            if number is None or not 0.0 < number <= 0.3:
                errors.append(f"guidance {group}.max_speed_mps must be between 0 and 0.3 m/s")

    mode = launch.get("mode", "full")
    if mode not in MODES:
        errors.append(f"launch mode must be one of {MODES}")
    if mode == "task":
        wanted = launch.get("objective_id", "")
        if wanted not in {str(o.get("id", "")) for o in objectives}:
            errors.append("Single-task mode: choose one of the switched-on objectives")
    if launch.get("use_remote_yolo") and not str(launch.get("inference_host", "")).strip():
        errors.append("Remote YOLO is on but the inference host is empty")
    settings = {**DEFAULT_LAUNCH, **launch}
    for name, path in required_camera_paths(mission_config, settings).items():
        if not path:
            key = "down_camera" if name == "bottom" else "front_camera"
            errors.append(
                f"The {name} camera device ({key}) is empty, but {_camera_users(mission_config, settings, name)} "
                f"uses the {name} camera: set the device, or set the objective's camera to "
                f"'{'front' if name == 'bottom' else 'bottom'}'"
            )
    if launch.get("record_video"):
        fps = _number(launch.get("video_fps"))
        if fps is None or not 1.0 <= fps <= 30.0:
            errors.append("Video frames per second must be between 1 and 30")
        if not (launch.get("use_remote_yolo") or launch.get("launch_yolo")):
            warnings.append("The detection video records YOLO's frames, but no YOLO is switched on")
    for key in LAUNCH_ARGS:
        if any(c.isspace() for c in str(launch.get(key, ""))):
            errors.append(f"launch setting {key} must not contain spaces")
    return {"errors": errors, "warnings": warnings}


def _camera_users(mission_config: dict, launch: dict, name: str) -> str:
    """Which objectives (or the octagon check) use this camera, for messages."""
    objectives = enabled_objectives(mission_config)
    if launch.get("mode") == "task":
        objectives = [o for o in objectives if o.get("id") == launch.get("objective_id")]
    users = [f"'{o.get('id')}'" for o in objectives
             if o.get("camera", "bottom" if o.get("type") == "BIN_DROP" else "front") == name]
    octagon_check = planner_section(mission_config).get("mission", {}).get("octagon_check")
    if octagon_check and launch.get("mode") != "task" and octagon_check.get("camera", "front") == name:
        users.append("octagon_check")
    return ", ".join(users) or "the mission"


def _arg(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def launch_command(launch: dict, mission_path: Path, guidance_path: Path) -> List[str]:
    """`ros2 launch` for this run. The planner always waits for the Start command."""
    settings = {**DEFAULT_LAUNCH, **launch}
    if settings["mode"] == "task":
        cmd = ["ros2", "launch", "auv_mission_planner", "auv_task_test.launch.py",
               f"objective_id:={settings['objective_id']}",
               f"skip_transit:={_arg(settings['skip_transit'])}"]
    else:
        cmd = ["ros2", "launch", "auv_mission_planner", "auv_full.launch.py"]
    cmd += [f"mission_config:={mission_path}", f"guidance_config:={guidance_path}", "wait_for_start:=true"]
    # ros2 launch refuses "name:=" with no value; an empty setting keeps the launch file's default
    cmd += [f"{key}:={_arg(settings[key])}" for key in LAUNCH_ARGS if _arg(settings[key]) != ""]
    return cmd


def bag_command(run_dir: Path) -> List[str]:
    return ["ros2", "bag", "record", "-o", str(run_dir / "bag"), *BAG_TOPICS]


def required_camera_paths(mission_config: dict, launch: dict) -> Dict[str, str]:
    """Camera devices the launch will open, by name."""
    if not launch.get("launch_vision", True):
        return {}
    objectives = enabled_objectives(mission_config)
    if launch.get("mode") == "task":
        objectives = [o for o in objectives if o.get("id") == launch.get("objective_id")]
    names = set()
    for obj in objectives:
        names.add(obj.get("camera", "bottom" if obj.get("type") == "BIN_DROP" else "front"))
    octagon_check = planner_section(mission_config).get("mission", {}).get("octagon_check")
    if octagon_check and launch.get("mode") != "task":
        names.add(octagon_check.get("camera", "front"))
    paths = {}
    for name in sorted(names):
        source = str(launch.get("down_camera" if name == "bottom" else "front_camera", ""))
        paths[name] = f"/dev/video{source}" if source.isdecimal() else source
    return paths


def camera_exists(path: str) -> bool:
    return bool(path) and os.path.exists(path)
