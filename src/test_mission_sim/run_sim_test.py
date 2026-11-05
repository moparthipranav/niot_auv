#!/usr/bin/env python3
"""Source-tree wrapper for the ROS-independent simulation test."""

from pathlib import Path
import sys

workspace_src = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(workspace_src / "test_mission"))
sys.path.insert(0, str(workspace_src / "test_mission_sim"))

from test_mission_sim.run_sim_test import main  # noqa: E402


if __name__ == "__main__":
    main()
