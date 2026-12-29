# Copyright (c) 2026 Kinova inc. All rights reserved.
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Every joint trajectory controller that is shipped checks that the arm reached its goal."""

from pathlib import Path

import pytest
import yaml

ARMS = Path(__file__).resolve().parent.parent / "arms"
SETTINGS = sorted(ARMS.glob("*/*/config/ros2_controllers.yaml"))


def test_settings_files_are_found():
    assert len(SETTINGS) >= 3, f"no controller settings under {ARMS}"


@pytest.mark.parametrize("path", SETTINGS, ids=lambda p: "/".join(p.parts[-4:-2]))
def test_trajectory_controller_has_goal_tolerances(path):
    params = yaml.safe_load(path.read_text())["joint_trajectory_controller"]["ros__parameters"]
    constraints = params.get("constraints", {})
    # Without a time limit the controller waits forever for an arm that does not arrive
    assert constraints.get("goal_time", 0.0) > 0.0, "constraints.goal_time is not set"
    for joint in params["joints"]:
        # Without a goal tolerance the controller reports "succeeded" when the time of the
        # trajectory is over, wherever the arm is
        goal = constraints.get(joint, {}).get("goal", 0.0)
        assert goal > 0.0, f"constraints.{joint}.goal is not set"
