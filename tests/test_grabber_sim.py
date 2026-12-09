"""Simulation-backed checks that the grabber's dashboard readout moves.

The grabber has no mechanism model: physics.py mirrors the motor's commanded
duty into its relative encoder so the dashboard shows spin/not-spin before the
grabber is built. These tests drive the real Arm commands under the simulated
HAL and read the encoder value the telemetry publishes.

The scheduler cancels every command while the robot is disabled, so each test
enables the robot first and only then schedules its command.
"""

from typing import TYPE_CHECKING

import pytest
import wpilib

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def _enable(control: "TestController") -> None:
    """Enter teleop enabled, where scheduled commands survive."""
    control.step_timing(seconds=0.2, autonomous=False, enabled=True)


def test_grab_command_spins_the_simulated_grabber(
    control: "TestController", robot: "Robot"
) -> None:
    """A grab command must read as forward spin on the encoder."""
    with control.run_robot():
        _enable(control)
        robot.arm.grabGamePiece().schedule()

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        # The exact free speed is a placeholder decision; thousands of rpm
        # prove the duty became a realistic spin instead of staying at zero.
        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() > 1000.0

        # The dashboard reads the same value; this is what the driver sees.
        assert (
            wpilib.SmartDashboard.getNumber("Arm/Grabber Motor Velocity (rpm)", 0.0)
            > 1000.0
        )


def test_release_command_spins_the_simulated_grabber_backwards(
    control: "TestController", robot: "Robot"
) -> None:
    """A release command must read as reverse spin on the encoder."""
    with control.run_robot():
        _enable(control)
        robot.arm.releaseGamePiece().schedule()

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() < -1000.0


def test_grabber_readout_stops_when_the_command_ends(
    control: "TestController", robot: "Robot"
) -> None:
    """Past the grab timeout the command ends and the readout returns to 0."""
    with control.run_robot():
        _enable(control)
        robot.arm.grabGamePiece().schedule()

        control.step_timing(seconds=1.2, autonomous=False, enabled=True)

        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() == pytest.approx(
            0.0
        )


def test_grabber_readout_is_zero_while_disabled(
    control: "TestController", robot: "Robot"
) -> None:
    """A duty left over from before disable must not keep the readout moving."""
    with control.run_robot():
        robot.arm.getGrabberMotor().set(1.0)

        control.step_timing(seconds=0.2, autonomous=False, enabled=False)

        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() == pytest.approx(
            0.0
        )
