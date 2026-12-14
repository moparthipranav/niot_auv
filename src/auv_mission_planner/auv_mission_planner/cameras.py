"""Which camera each objective uses. Shared by the planner and the launch files."""
import os

import yaml

CAMERAS = ("front", "bottom")


def camera_for(objective: dict) -> str:
    """Return the objective's `camera` setting, or the usual one for its type."""
    default = "bottom" if objective.get("type") == "BIN_DROP" else "front"
    camera = objective.get("camera", default)
    if camera not in CAMERAS:
        raise ValueError(f"Objective '{objective.get('id')}': camera must be one of {CAMERAS}, not '{camera}'")
    return camera


def required_cameras(mission_config: str, objective_id: str = "") -> set:
    """Cameras needed for one objective, or for the whole mission if no id is given."""
    with open(mission_config, "r", encoding="utf-8") as f:
        config = yaml.safe_load(f) or {}
    planner = config.get("bt_mission_planner", {}).get("ros__parameters", {})
    users = [o for o in planner.get("objectives", []) if not objective_id or o.get("id") == objective_id]
    octagon_check = planner.get("mission", {}).get("octagon_check")
    if octagon_check and not objective_id:  # single-objective tests surface in place
        users.append({"id": "octagon_check", **octagon_check})
    return {camera_for(user) for user in users}


def check_camera(name: str, source: str) -> None:
    """Raise if the camera device or video file does not exist."""
    path = f"/dev/video{source}" if source.isdecimal() else source
    if not os.path.exists(path):
        argument = "down_camera" if name == "bottom" else "front_camera"
        raise RuntimeError(
            f"The {name} camera '{path}' was not found. List cameras with "
            f"'ls -l /dev/v4l/by-id/' and pass {argument}:=<device path>, or create "
            f"the /dev/auv_{argument} udev symlink."
        )
