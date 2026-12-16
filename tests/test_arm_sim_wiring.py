"""Simulation-backed checks that the arm drives itself toward its goal.

test_arm_model.py covers the rigid-body model itself. This file proves the
wiring: the goal the subsystem is given reaches the model's voltage, and the
model's joint state reaches the absolute encoders the control loop reads back.

The control loop lives in Arm.periodic(), so none of these tests install a
command to tick it. If they ever need one, the loop has moved back into a
command and this file is the alarm.
"""

import math
from typing import TYPE_CHECKING

import pytest
import rev

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def test_second_stage_encoder_is_read_as_a_relative_joint_angle(
    control: "TestController", robot: "Robot"
) -> None:
    """The second-stage encoder measures absolute link 2 angle, not elbow angle.

    Writing 45 degrees on the shoulder and 72 degrees absolute on link 2 must
    read back as a 27 degree elbow joint angle, with the velocities likewise
    differenced.
    """
    with control.run_robot():
        first_encoder = rev.SparkRelativeEncoderSim(
            robot.arm.getFirstStageEncoderMotor()
        )
        second_encoder = rev.SparkRelativeEncoderSim(
            robot.arm.getSecondStageEncoderMotor()
        )
        first_encoder.setPosition(0.5)
        first_encoder.setVelocity(2.0)
        second_encoder.setPosition(0.8)
        second_encoder.setVelocity(5.0)

        first_angle, second_angle = robot.arm.getAngles()
        first_velocity, second_velocity = robot.arm.getVelocities()

        first_position_conversion = (
            ArmConstants.kAbsEncoderPosistionConversionFactor1
        )
        second_position_conversion = (
            ArmConstants.kAbsEncoderPosistionConversionFactor2
        )
        first_velocity_conversion = (
            ArmConstants.kAbsEncoderVelocityConversionFactor1
        )
        second_velocity_conversion = (
            ArmConstants.kAbsEncoderVelocityConversionFactor2
        )
        assert first_angle == pytest.approx(0.5 * first_position_conversion)
        assert second_angle == pytest.approx(
            0.8 * second_position_conversion - 0.5 * first_position_conversion
        )
        assert first_velocity == pytest.approx(2.0 * first_velocity_conversion)
        assert second_velocity == pytest.approx(
            5.0 * second_velocity_conversion
            - 2.0 * first_velocity_conversion
        )


def test_goal_moves_the_simulated_arm_with_no_command(
    control: "TestController", robot: "Robot"
) -> None:
    """A goal alone must move the arm, driven only by periodic()."""
    with control.run_robot():
        robot.arm.setGoal(0.4, 0.0)

        control.step_timing(seconds=2.0, autonomous=False, enabled=True)

        first_stage_angle, _ = robot.arm.getAngles()
        assert first_stage_angle == pytest.approx(0.4, abs=0.15)


def test_go_to_command_finishes_on_arrival(
    control: "TestController", robot: "Robot"
) -> None:
    """goTo must end on atGoal(), not sit until its timeout."""
    with control.run_robot():
        # Commands cannot be scheduled while the robot is disabled; enable for
        # one tick first so the scheduler accepts the command.
        control.step_timing(seconds=0.1, autonomous=False, enabled=True)

        command = robot.arm.goTo(1.0, -0.2)
        command.schedule()

        elapsed = 0.0
        while elapsed < ArmConstants.kMoveTimeoutSeconds:
            control.step_timing(seconds=0.1, autonomous=False, enabled=True)
            elapsed += 0.1
            if not command.isScheduled():
                break

        assert not command.isScheduled(), "goTo never finished"
        assert robot.arm.atGoal(), "goTo finished before reaching the goal"
        assert elapsed < ArmConstants.kMoveTimeoutSeconds, "goTo timed out"


def test_go_to_holds_the_arm_requirement(
    control: "TestController", robot: "Robot"
) -> None:
    """goTo must own the arm so nothing can re-goal it mid-move."""
    with control.run_robot():
        command = robot.arm.goTo(0.3, 0.0)
        assert command.hasRequirement(robot.arm)


def test_goal_is_clamped_to_mechanical_travel(
    control: "TestController", robot: "Robot"
) -> None:
    """A goal past the travel limit must land on the limit, not past it."""
    with control.run_robot():
        robot.arm.setGoal(
            ArmConstants.kFirstStageMaxAngle + 1.0,
            ArmConstants.kSecondStageMinAngle - 1.0,
        )

        goal_first, goal_second = robot.arm._goal
        assert goal_first == pytest.approx(ArmConstants.kFirstStageMaxAngle)
        assert goal_second == pytest.approx(ArmConstants.kSecondStageMinAngle)


def test_arrival_tolerance_is_configured(
    control: "TestController", robot: "Robot"
) -> None:
    """atGoal() is only meaningful if the tolerance was actually set."""
    with control.run_robot():
        assert robot.arm.getFirstStagePid().getPositionTolerance() == pytest.approx(
            ArmConstants.kArrivalToleranceRadians
        )
        assert robot.arm.getSecondStagePid().getPositionTolerance() == pytest.approx(
            ArmConstants.kArrivalToleranceRadians
        )
