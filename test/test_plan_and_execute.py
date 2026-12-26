"""One real plan-and-execute run, from the launch file the README documents.

This is the half a unit test cannot do: it brings up the mock system, the trajectory controller and
move_group, asks for a pose, executes the plan, and reads the number the node prints for where the arm
actually ended up. A green run of this file is the evidence that the arm moves; the gtest beside it is
the evidence that the number means what it says.
"""
import os
import re
import unittest

import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    share = get_package_share_directory("arm6_moveit")
    launch_file = os.path.join(share, "launch", "plan_and_execute.launch.py")
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(launch_file)),
        launch_testing.actions.ReadyToTest(),
    ])


class TestPlanAndExecute(unittest.TestCase):
    def test_the_arm_reaches_the_pose_it_was_given(self, proc_output):
        proc_output.assertWaitFor("RESULT position_error_mm=", timeout=150)
        text = "".join(
            output.text.decode() if isinstance(output.text, bytes) else str(output.text)
            for output in proc_output)
        match = re.search(
            r"RESULT position_error_mm=([0-9.]+) orientation_error_deg=([0-9.]+) "
            r"trajectory_points=(\d+)", text)
        self.assertIsNotNone(match, "the result line is not in the output:\n%s" % text[-3000:])
        position_mm = float(match.group(1))
        orientation_deg = float(match.group(2))
        points = int(match.group(3))
        print("measured: %.3f mm, %.3f deg, %d trajectory points" %
              (position_mm, orientation_deg, points))
        self.assertGreater(points, 1, "a one-point trajectory is not a plan")
        self.assertLessEqual(position_mm, 5.0)
        self.assertLessEqual(orientation_deg, 2.0)
