"""Sensor-injection tests for the arm subsystem.

There is no arm mechanism physics yet. These tests write the first stage's
absolute encoder directly through REV's simulation API, then check that the
real control loop reacts correctly. That validates units, direction, profile
behavior, and feedforward wiring without the physical arm.

REV sim writes are visible immediately, so no sim tick is required (unlike
the Phoenix CANcoder used by the swerve modules).

Run with: python -m robotpy test
"""
'''
import math
from typing import TYPE_CHECKING

import pytest
import rev
import wpilib

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def _write_encoder_state(
    robot: "Robot", angle_rad: float, velocity_rad_s: float = 0.0
) -> None:
    """Write the first stage angle and velocity into the sim encoder.

    :param angle_rad: First stage angle in radians (0 = horizontal).
    :param velocity_rad_s: First stage angular velocity in radians/second.
    """
    # The sim API takes encoder rotations; the subsystem converts to radians.
    sim = rev.SparkAbsoluteEncoderSim(robot.arm.getFirstStageMotors()[0])
    sim.setPosition(
        angle_rad / ArmConstants.kAbsEncoderPosistionConversionFactor
    )
    sim.setVelocity(
        velocity_rad_s / ArmConstants.kAbsEncoderVelocityConversionFactor
    )


def _commanded_voltage(robot: "Robot") -> float:
    """Return the voltage most recently commanded to the first stage."""
    # In simulation SparkMax.get() is the commanded duty cycle, while
    # getAppliedOutput() stays 0 until a mechanism model writes it.
    motor = robot.arm.getFirstStageMotors()[0]
    return motor.get() * motor.getBusVoltage()


def _run_control_loop(robot: "Robot", goal_rad: float, loops: int = 5) -> None:
    """Call the position loop repeatedly so the motion profile advances."""
    for _ in range(loops):
        robot.arm.setDesiredAngle(goal_rad)


def test_encoder_reads_back_injected_radians(
    control: "TestController", robot: "Robot"
) -> None:
    """Injected encoder rotations are reported as radians."""
    with control.run_robot():
        _write_encoder_state(robot, math.pi / 4, 1.5)

        assert robot.arm.getFirstStageAngle() == pytest.approx(math.pi / 4)
        assert robot.arm.getFirstStageVelocity() == pytest.approx(1.5)


def test_below_goal_commands_positive_voltage(
    control: "TestController", robot: "Robot"
) -> None:
    """An arm below its goal must be driven toward increasing angle."""
    with control.run_robot():
        _write_encoder_state(robot, 0.0)
        robot.arm.getFirstStagePid().reset(0.0)

        _run_control_loop(robot, math.pi / 2)

        # The feedforward also pulls upward here, so check the PID correction
        # too rather than only the total voltage.
        assert robot.arm._last_pid_output > 0.0
        assert _commanded_voltage(robot) > 0.0


def test_above_goal_commands_downward_correction(
    control: "TestController", robot: "Robot"
) -> None:
    """An arm above its goal must get a downward PID correction."""
    with control.run_robot():
        _write_encoder_state(robot, 1.0)
        robot.arm.getFirstStagePid().reset(1.0)

        _run_control_loop(robot, 0.0)

        # Gravity feedforward can keep the total voltage positive at this
        # angle; the correction itself must point down.
        assert robot.arm._last_pid_output < 0.0


def test_at_goal_commands_hold_voltage(
    control: "TestController", robot: "Robot"
) -> None:
    """At the goal the PID is silent and only gravity feedforward remains."""
    with control.run_robot():
        _write_encoder_state(robot, 0.7)
        robot.arm.getFirstStagePid().reset(0.7)

        _run_control_loop(robot, 0.7)

        assert robot.arm._last_pid_output == pytest.approx(0.0, abs=1e-6)
        assert _commanded_voltage(robot) == pytest.approx(
            robot.arm._first_stage_arm_feedforward.calculate(0.7, 0.0),
            abs=1e-6,
        )


def test_profile_limits_the_first_step(
    control: "TestController", robot: "Robot"
) -> None:
    """A step command must ramp the setpoint instead of jumping to the goal."""
    with control.run_robot():
        _write_encoder_state(robot, 0.0)
        pid = robot.arm.getFirstStagePid()
        pid.reset(0.0)

        robot.arm.setDesiredAngle(math.pi / 2)

        setpoint = pid.getSetpoint()
        assert pid.getGoal().position == pytest.approx(math.pi / 2)
        assert 0.0 < setpoint.position < math.pi / 2
        assert abs(setpoint.velocity) <= ArmConstants.kMaxAngularSpeed


def test_all_first_stage_motors_get_the_same_voltage(
    control: "TestController", robot: "Robot"
) -> None:
    """All motors on the first stage are driven with one command."""
    with control.run_robot():
        _write_encoder_state(robot, 0.0)
        robot.arm.getFirstStagePid().reset(0.0)

        _run_control_loop(robot, math.pi / 2)

        voltages = [
            motor.get() * motor.getBusVoltage()
            for motor in robot.arm.getFirstStageMotors()
        ]
        assert voltages == pytest.approx([voltages[0]] * len(voltages))


def test_publish_telemetry_updates_the_mechanism(
    control: "TestController", robot: "Robot"
) -> None:
    """The Mechanism2d and dashboard follow the injected arm state."""
    with control.run_robot():
        _write_encoder_state(robot, math.pi / 4)
        robot.arm.getFirstStagePid().reset(math.pi / 4)

        robot.arm.publishTelemetry()

        # Green ligament is measured, red is the profile setpoint.
        assert robot.arm._arm_ligament.getAngle() == pytest.approx(45.0)
        assert robot.arm._setpoint_ligament.getAngle() == pytest.approx(45.0)
        assert wpilib.SmartDashboard.getNumber(
            "Arm/Angle (deg)", 0.0
        ) == pytest.approx(45.0)


def test_feedforward_uses_profile_setpoint_not_measurement(
    control: "TestController", robot: "Robot"
) -> None:
    """Feedforward must see the planned state, not the measured one.

    Regression test for feeding ``ArmFeedforward`` the current angle and
    velocity: that makes the profile's velocity request invisible and turns
    encoder noise into motor voltage.
    """
    with control.run_robot():
        _write_encoder_state(robot, 0.0)
        pid = robot.arm.getFirstStagePid()
        pid.reset(0.0)

        class _RecordingFeedforward:
            def __init__(self) -> None:
                self.calls: list[tuple[float, float]] = []

            def calculate(self, position: float, velocity: float) -> float:
                self.calls.append((position, velocity))
                return 0.0

        recorder = _RecordingFeedforward()
        robot.arm._first_stage_arm_feedforward = recorder

        _run_control_loop(robot, math.pi / 2, loops=10)

        setpoint = pid.getSetpoint()
        position, velocity = recorder.calls[-1]
        assert position == pytest.approx(setpoint.position)
        assert velocity == pytest.approx(setpoint.velocity)
        # The profile moved even though the measured arm did not.
        assert position > 0.0
        assert robot.arm.getFirstStageAngle() == pytest.approx(0.0)
'''