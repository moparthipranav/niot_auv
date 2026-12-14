"""Each launch must open exactly the cameras its tasks use, or refuse to start."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription

from auv_mission_planner.cameras import camera_for, required_cameras

PACKAGE = Path(__file__).resolve().parents[1]
CONFIG = PACKAGE / "mission_config.yaml"


def load_launch(name):
    spec = importlib.util.spec_from_file_location(name, PACKAGE / "launch" / f"{name}.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def started_cameras(tmp_path, objective_id="", missing=(), launch_vision="true"):
    context = LaunchContext()
    context.launch_configurations.update(
        mission_config=str(CONFIG), objective_id=objective_id, launch_vision=launch_vision
    )
    for argument in ("front_camera", "down_camera"):
        device = tmp_path / argument
        if argument not in missing:
            device.touch()
        context.launch_configurations[argument] = str(device)
    nodes = load_launch("auv_base")._start_cameras(context)
    return [node._Node__node_name for node in nodes]


def test_bin_drop_opens_only_the_downward_camera(tmp_path):
    assert started_cameras(tmp_path, "marker_bin_drop", missing=["front_camera"]) == ["bottom_camera"]


def test_full_mission_opens_both_cameras(tmp_path):
    assert started_cameras(tmp_path) == ["bottom_camera", "front_camera"]


@pytest.mark.parametrize("objective_id, missing", [
    ("marker_bin_drop", "down_camera"), ("", "down_camera"), ("", "front_camera"),
])
def test_missing_camera_stops_launch(tmp_path, objective_id, missing):
    with pytest.raises(RuntimeError, match=f"{missing}:="):
        started_cameras(tmp_path, objective_id, missing=[missing])


def test_vision_can_be_left_out(tmp_path):
    missing = ["front_camera", "down_camera"]
    assert started_cameras(tmp_path, missing=missing, launch_vision="false") == []


def test_bin_drop_launch_selects_the_bin_objective():
    entities = load_launch("auv_bin_drop_test").generate_launch_description().entities
    include = next(e for e in entities if isinstance(e, IncludeLaunchDescription))
    assert dict(include.launch_arguments)["objective_id"] == "marker_bin_drop"
    assert required_cameras(str(CONFIG), "marker_bin_drop") == {"bottom"}


def test_misspelt_camera_is_rejected():
    with pytest.raises(ValueError, match="camera must be one of"):
        camera_for({"id": "task", "camera": "botom"})
