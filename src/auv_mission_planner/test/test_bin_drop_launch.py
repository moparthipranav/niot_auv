"""The bin-drop launch must use the downward camera or refuse to start."""
import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext

LAUNCH = Path(__file__).resolve().parents[1] / "launch" / "auv_bin_drop_test.launch.py"


def load_launch():
    spec = importlib.util.spec_from_file_location("bin_drop_launch", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_missing_downward_camera_stops_launch():
    context = LaunchContext()
    context.launch_configurations["down_camera"] = "/dev/does_not_exist"
    with pytest.raises(RuntimeError, match="Downward camera"):
        load_launch()._check_down_camera(context)


def test_existing_camera_path_is_accepted(tmp_path):
    camera = tmp_path / "camera"
    camera.touch()
    context = LaunchContext()
    context.launch_configurations["down_camera"] = str(camera)
    assert load_launch()._check_down_camera(context) == []
