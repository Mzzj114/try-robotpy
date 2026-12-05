"""Tests for the first stage arm physics model.

The model in ``physics.py`` is a plain rigid-body simulation with no HAL
dependencies, so most of these tests step it directly. One integration test
runs the real robot to prove the model is wired to the arm's Spark MAX
command and absolute encoder.
"""
'''
import math
from typing import TYPE_CHECKING

import commands2
import pytest
from wpimath.controller import ArmFeedforward
from wpimath.system.plant import DCMotor

from constants import ArmConstants
from physics import _ArmSim

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def _step(sim: _ArmSim, voltage: float, seconds: float, dt: float = 0.005) -> None:
    """Advance the model at a steady timestep."""
    for _ in range(round(seconds / dt)):
        sim.update(voltage, dt)


def _voltage_to_hold(angle_rad: float) -> float:
    """Voltage that balances gravity at ``angle_rad`` (model check)."""
    motor = DCMotor.neoVortex(len(ArmConstants.kFirstStageMotorIDs))
    gear_ratio = 1.0 / ArmConstants.kFirstStageGearRatio
    gravity_torque = (
        ArmConstants.kFirstStageArmMassKg
        * 9.81
        * (ArmConstants.kFirstStageArmLengthMeters / 2.0)
        * math.cos(angle_rad)
    )
    return gravity_torque / (
        gear_ratio
        * ArmConstants.kFirstStageArmEfficiency
        * motor.Kt
        / motor.R
    )


def test_gravity_pulls_the_arm_down() -> None:
    """With no voltage the arm falls toward horizontal."""
    sim = _ArmSim(math.pi / 4)
    _step(sim, 0.0, 0.2)

    assert sim.angle < math.pi / 4
    assert sim.velocity < 0.0


def test_holding_voltage_balances_gravity() -> None:
    """The computed gravity voltage holds the arm at a fixed angle."""
    angle = math.pi / 4
    sim = _ArmSim(angle)
    _step(sim, _voltage_to_hold(angle), 1.0)

    assert sim.angle == pytest.approx(angle, abs=1e-3)
    assert sim.velocity == pytest.approx(0.0, abs=1e-3)


def test_positive_voltage_raises_the_arm() -> None:
    """Positive voltage above the hold value must produce upward motion."""
    angle = math.pi / 4
    sim = _ArmSim(angle)
    _step(sim, _voltage_to_hold(angle) + 0.05, 0.2)

    assert sim.angle > angle
    assert sim.velocity > 0.0


def test_lower_stop_holds_the_arm_at_horizontal() -> None:
    """Gravity cannot push the arm below its stowed position."""
    sim = _ArmSim(0.02)
    _step(sim, 0.0, 1.0)

    assert sim.angle == pytest.approx(ArmConstants.kFirstStageMinAngle)
    assert sim.velocity == pytest.approx(0.0)


def test_upper_stop_limits_travel() -> None:
    """The arm cannot be driven past its upper mechanical limit."""
    sim = _ArmSim(ArmConstants.kFirstStageMaxAngle - 0.02)
    _step(sim, 12.0, 1.0)

    assert sim.angle == pytest.approx(ArmConstants.kFirstStageMaxAngle)
    assert sim.velocity == pytest.approx(0.0)


def test_encoder_output_matches_the_arm_angle() -> None:
    """The model reports angle and velocity in encoder rotations."""
    sim = _ArmSim(math.pi / 4)
    sim.velocity = 1.0

    assert sim.encoder_rotations * ArmConstants.kAbsEncoderPosistionConversionFactor == (
        pytest.approx(math.pi / 4)
    )
    assert (
        sim.encoder_rotations_per_second
        * ArmConstants.kAbsEncoderVelocityConversionFactor
    ) == pytest.approx(1.0)


def test_configured_feedforward_holds_the_arm_at_rest() -> None:
    """The tuned kG/kV must balance gravity in the model at any angle.

    This couples the feedforward gains back to the mechanism constants:
    changing mass, length, or gear ratio without retuning kG will fail here.
    """
    feedforward = ArmFeedforward(
        ArmConstants.kFirstStageArmS,
        ArmConstants.kFirstStageArmG,
        ArmConstants.kFirstStageArmV,
    )

    for angle in (0.0, 0.5, 1.0):
        sim = _ArmSim(angle)

        for _ in range(200):
            sim.update(feedforward.calculate(sim.angle, 0.0), 0.005)

        assert sim.angle == pytest.approx(angle, abs=2e-3)


def test_arm_command_moves_the_simulated_arm(
    control: "TestController", robot: "Robot"
) -> None:
    """End-to-end: an arm command drives the simulated mechanism.

    The arm has no default command, so the test installs one rather than
    relying on a controller binding. Default commands start when the
    scheduler runs, even though scheduling directly while disabled does not.
    """
    with control.run_robot():
        assert robot.arm.getFirstStageAngle() == pytest.approx(0.0)

        goal = math.pi / 2
        robot.arm.setDefaultCommand(
            commands2.RunCommand(
                lambda: robot.arm.setDesiredAngle(goal), robot.arm
            )
        )

        control.step_timing(seconds=1.0, autonomous=False, enabled=True)

        angle = robot.arm.getFirstStageAngle()
        assert 0.05 < angle <= ArmConstants.kFirstStageMaxAngle
'''