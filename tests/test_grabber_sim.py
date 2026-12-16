"""Simulation-backed contract tests for the grabber commands and readout.

The grabber has no mechanism model: physics.py mirrors the commanded duty at
ArmConstants.kGrabberFreeSpeedRpm into its encoder so the dashboard shows
spin/not-spin before the grabber is built. These tests drive the real Arm
commands under the simulated HAL and check direction, stopping behavior, and
telemetry rather than a placeholder absolute RPM threshold.
"""

from typing import TYPE_CHECKING

import pytest
import wpilib

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def _enable(control: "TestController") -> None:
    """Enter teleop enabled, where scheduled commands survive."""
    control.step_timing(seconds=0.2, autonomous=False, enabled=True)


def _step_until_command_ends(
    control: "TestController", command, max_seconds: float
) -> float:
    elapsed = 0.0
    while command.isScheduled() and elapsed < max_seconds:
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        elapsed += 0.2
    return elapsed


def test_grab_command_spins_the_simulated_grabber_forward(
    control: "TestController", robot: "Robot"
) -> None:
    """A grab command commands positive spin at the configured free speed."""
    with control.run_robot():
        _enable(control)
        command = robot.arm.grabGamePiece()
        command.schedule()

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        velocity = robot.arm.getGrabberMotor().getEncoder().getVelocity()
        assert velocity == pytest.approx(ArmConstants.kGrabberFreeSpeedRpm)
        command.cancel()


def test_release_command_spins_the_simulated_grabber_backwards(
    control: "TestController", robot: "Robot"
) -> None:
    """A release command commands reverse spin at the configured free speed."""
    with control.run_robot():
        _enable(control)
        command = robot.arm.releaseGamePiece()
        command.schedule()

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        velocity = robot.arm.getGrabberMotor().getEncoder().getVelocity()
        assert velocity == pytest.approx(-ArmConstants.kGrabberFreeSpeedRpm)
        command.cancel()


def test_grabber_telemetry_matches_motor_encoder(
    control: "TestController", robot: "Robot"
) -> None:
    """The dashboard RPM readout publishes the encoder's observed velocity."""
    with control.run_robot():
        _enable(control)
        command = robot.arm.grabGamePiece()
        command.schedule()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        measured = robot.arm.getGrabberMotor().getEncoder().getVelocity()
        robot.arm.publishTelemetry()
        published = wpilib.SmartDashboard.getNumber(
            "Arm/Grabber Motor Velocity (rpm)", 0.0
        )

        assert published == pytest.approx(measured)
        command.cancel()


def test_grabber_spin_stops_when_the_grab_command_ends(
    control: "TestController", robot: "Robot"
) -> None:
    """Finishing or timing out the grab command returns the readout to zero."""
    with control.run_robot():
        _enable(control)
        command = robot.arm.grabGamePiece()
        command.schedule()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() > 0.0

        elapsed = _step_until_command_ends(
            control, command, ArmConstants.kGrabberTimeoutSeconds + 1.0
        )

        assert not command.isScheduled()
        assert elapsed <= ArmConstants.kGrabberTimeoutSeconds + 1.0 + 1e-9
        # One more physics tick publishes the stopped motor duty to the encoder.
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() == pytest.approx(
            0.0
        )


def test_cancelling_grab_stops_the_grabber(
    control: "TestController", robot: "Robot"
) -> None:
    """Cancelling the command must command zero duty immediately."""
    with control.run_robot():
        _enable(control)
        command = robot.arm.grabGamePiece()
        command.schedule()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        assert robot.arm.getGrabberMotor().getEncoder().getVelocity() > 0.0

        command.cancel()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        assert not command.isScheduled()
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
