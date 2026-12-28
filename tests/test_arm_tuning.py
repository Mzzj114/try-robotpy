"""Tests for live arm PID/feedforward tuning through SmartDashboard."""

import math
from typing import TYPE_CHECKING

import pytest
from wpilib import SmartDashboard

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def test_dashboard_goal_inputs_clamp_to_mechanical_travel(
    control: "TestController", robot: "Robot"
) -> None:
    """Out-of-range dashboard goals clamp to each joint's travel limits."""
    with control.run_robot():
        SmartDashboard.putNumber("Arm/First Stage Goal (deg)", 1000.0)
        SmartDashboard.putNumber("Arm/Second Stage Goal (deg)", 1000.0)
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        goal = robot.arm.getGoal()
        assert goal[0] == pytest.approx(ArmConstants.kFirstStageMaxAngle)
        assert goal[1] == pytest.approx(ArmConstants.kSecondStageMaxAngle)

        SmartDashboard.putNumber("Arm/First Stage Goal (deg)", -1000.0)
        SmartDashboard.putNumber("Arm/Second Stage Goal (deg)", -1000.0)
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        goal = robot.arm.getGoal()
        assert goal[0] == pytest.approx(ArmConstants.kFirstStageMinAngle)
        assert goal[1] == pytest.approx(ArmConstants.kSecondStageMinAngle)