"""Simulation-backed check that the arm model drives the control loop.

test_arm_model.py covers the rigid-body model itself. This file proves the
wiring: the voltage the subsystem commands reaches the model, and the model's
joint state reaches the absolute encoders the subsystem reads back.
"""

from typing import TYPE_CHECKING

import commands2
import pytest

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def test_hold_command_raises_the_simulated_arm(
    control: "TestController", robot: "Robot"
) -> None:
    """Commanding a raised pose must move the simulated first stage with it."""
    with control.run_robot():
        # The arm has no default command, so install one for the test.
        robot.arm.setDefaultCommand(
            commands2.RunCommand(
                lambda: robot.arm.setDesiredAngle(0.4, 0.0), robot.arm
            )
        )

        control.step_timing(seconds=2.0, autonomous=False, enabled=True)

        first_stage_angle, _ = robot.arm.getAngles()
        assert first_stage_angle == pytest.approx(0.4, abs=0.15)
