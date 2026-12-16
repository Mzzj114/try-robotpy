"""Simulation-backed contract tests for the arm subsystem.

Test arm model behavior lives in test_arm_model.py. This file checks the
subsystem contract: physical encoder readings map to the joint coordinate
system, goals are clamped and observable, and goTo has clear lifecycle
behavior.

Spark MAX encoder simulation writes are in raw motor-shaft turns and RPM.
The independent constants below describe the physical encoder gearing, so
these tests do not derive their expectations from the production conversion
factors they are intended to verify.
"""

import math
from typing import TYPE_CHECKING

import pytest
import rev

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


# The first-stage encoder turns once per four radians of arm travel; the
# second-stage encoder turns once per ten radians of base-absolute link angle.
_FIRST_ENCODER_RADIANS_PER_TURN = 2.0 * math.pi / 4.0
_SECOND_ENCODER_RADIANS_PER_TURN = 2.0 * math.pi / 10.0


def _write_joint_sensors(
    robot: "Robot",
    first_angle: float,
    relative_elbow_angle: float,
    first_velocity: float = 0.0,
    relative_elbow_velocity: float = 0.0,
) -> None:
    """Inject physical joint position/velocity through the encoder sims.

    :param first_angle: theta1 in radians from horizontal, CCW positive.
    :param relative_elbow_angle: theta2 in radians relative to link 1.
    :param first_velocity: theta1dot in radians per second.
    :param relative_elbow_velocity: theta2dot in radians per second.
    """
    first_encoder = rev.SparkRelativeEncoderSim(
        robot.arm.getFirstStageEncoderMotor()
    )
    second_encoder = rev.SparkRelativeEncoderSim(
        robot.arm.getSecondStageEncoderMotor()
    )

    first_encoder.setPosition(first_angle / _FIRST_ENCODER_RADIANS_PER_TURN)
    first_encoder.setVelocity(
        first_velocity * 60.0 / _FIRST_ENCODER_RADIANS_PER_TURN
    )

    absolute_link_angle = first_angle + relative_elbow_angle
    absolute_link_velocity = first_velocity + relative_elbow_velocity
    second_encoder.setPosition(
        absolute_link_angle / _SECOND_ENCODER_RADIANS_PER_TURN
    )
    second_encoder.setVelocity(
        absolute_link_velocity * 60.0 / _SECOND_ENCODER_RADIANS_PER_TURN
    )


def test_encoders_report_joint_angles_relative_to_the_first_stage(
    control: "TestController", robot: "Robot"
) -> None:
    """Link 2 is measured from the base; the arm reports its elbow angle."""
    with control.run_robot():
        shoulder = math.radians(45.0)
        absolute_link = math.radians(72.0)
        shoulder_velocity = math.radians(30.0)
        absolute_link_velocity = math.radians(120.0)

        _write_joint_sensors(
            robot,
            shoulder,
            absolute_link - shoulder,
            shoulder_velocity,
            absolute_link_velocity - shoulder_velocity,
        )

        first_angle, second_angle = robot.arm.getAngles()
        first_velocity, second_velocity = robot.arm.getVelocities()

        assert first_angle == pytest.approx(math.radians(45.0))
        assert second_angle == pytest.approx(math.radians(27.0))
        assert first_velocity == pytest.approx(math.radians(30.0))
        assert second_velocity == pytest.approx(math.radians(90.0))


@pytest.mark.parametrize(
    ("requested", "expected"),
    [
        (
            (ArmConstants.kFirstStageMinAngle - 1.0, 0.0),
            (ArmConstants.kFirstStageMinAngle, 0.0),
        ),
        (
            (ArmConstants.kFirstStageMaxAngle + 1.0, 0.0),
            (ArmConstants.kFirstStageMaxAngle, 0.0),
        ),
        (
            (0.0, ArmConstants.kSecondStageMinAngle - 1.0),
            (0.0, ArmConstants.kSecondStageMinAngle),
        ),
        (
            (0.0, ArmConstants.kSecondStageMaxAngle + 1.0),
            (0.0, ArmConstants.kSecondStageMaxAngle),
        ),
    ],
)
def test_goal_is_clamped_to_mechanical_travel(
    control: "TestController",
    robot: "Robot",
    requested: tuple[float, float],
    expected: tuple[float, float],
) -> None:
    """Out-of-range requests clamp on each side of both joints' travel."""
    with control.run_robot():
        robot.arm.setGoal(*requested)
        assert robot.arm.getGoal() == pytest.approx(expected)

        in_range = (0.4, -0.3)
        robot.arm.setGoal(*in_range)
        assert robot.arm.getGoal() == pytest.approx(in_range)


@pytest.mark.parametrize(
    ("first_error_fraction", "second_error_fraction", "expected_at_goal"),
    [
        (0.5, 0.5, True),
        (-0.5, -0.5, True),
        (2.0, 0.5, False),
        (-2.0, 0.5, False),
        (0.5, 2.0, False),
        (0.5, -2.0, False),
        (-2.0, -2.0, False),
    ],
)
def test_at_goal_requires_both_joints_within_tolerance(
    control: "TestController",
    robot: "Robot",
    first_error_fraction: float,
    second_error_fraction: float,
    expected_at_goal: bool,
) -> None:
    """Arrival is a symmetric measured-to-goal contract for both joints."""
    goal = (0.4, -0.2)
    tolerance = ArmConstants.kArrivalToleranceRadians

    with control.run_robot():
        robot.arm.setGoal(*goal)
        _write_joint_sensors(
            robot,
            goal[0] + first_error_fraction * tolerance,
            goal[1] + second_error_fraction * tolerance,
        )

        assert robot.arm.atGoal() is expected_at_goal


def test_goal_alone_drives_the_simulated_arm_to_arrival_with_no_command(
    control: "TestController", robot: "Robot"
) -> None:
    """Setting a goal alone moves the arm to atGoal() through periodic()."""
    target = (-1.0, 0.0)
    with control.run_robot():
        robot.arm.setGoal(*target)
        elapsed = 0.0
        while (
            elapsed < ArmConstants.kMoveTimeoutSeconds
            and not robot.arm.atGoal()
        ):
            control.step_timing(seconds=0.2, autonomous=False, enabled=True)
            elapsed += 0.2

        assert robot.arm.atGoal()
        first_stage_angle, second_stage_angle = robot.arm.getAngles()
        assert first_stage_angle == pytest.approx(
            target[0], abs=ArmConstants.kArrivalToleranceRadians
        )
        assert second_stage_angle == pytest.approx(
            target[1], abs=ArmConstants.kArrivalToleranceRadians
        )


def test_go_to_requests_the_specified_pose(
    control: "TestController", robot: "Robot"
) -> None:
    """Scheduling goTo establishes the requested clamped goal."""
    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        requested = (0.3, -0.2)
        command = robot.arm.goTo(*requested)
        command.schedule()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        assert robot.arm.getGoal() == pytest.approx(requested)
        command.cancel()


def test_go_to_remains_scheduled_before_arrival(
    control: "TestController",
    robot: "Robot",
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """goTo does not finish while atGoal reports not arrived."""
    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        monkeypatch.setattr(robot.arm, "atGoal", lambda: False)

        command = robot.arm.goTo(1.0, -0.2)
        command.schedule()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        assert command.isScheduled()
        command.cancel()


def test_go_to_holds_the_arm_requirement(
    control: "TestController", robot: "Robot"
) -> None:
    """goTo owns the arm so nothing else can re-goal it mid-move."""
    with control.run_robot():
        command = robot.arm.goTo(0.3, 0.0)
        assert command.hasRequirement(robot.arm)


def test_go_to_finishes_when_both_joints_within_arrival_tolerance(
    control: "TestController", robot: "Robot"
) -> None:
    """goTo ends on atGoal() rather than waiting for its safety timeout."""
    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        current_pose = robot.arm.getAngles()

        command = robot.arm.goTo(*current_pose)
        command.schedule()
        assert robot.arm.atGoal()
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        assert not command.isScheduled()


def test_go_to_times_out_when_the_arm_never_arrives(
    control: "TestController", robot: "Robot", monkeypatch: pytest.MonkeyPatch
) -> None:
    """The safety timeout ends a move that atGoal never accepts."""
    monkeypatch.setattr(ArmConstants, "kMoveTimeoutSeconds", 0.2)

    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        monkeypatch.setattr(robot.arm, "atGoal", lambda: False)

        command = robot.arm.goTo(1.2, -0.5)
        command.schedule()
        control.step_timing(seconds=0.6, autonomous=False, enabled=True)

        assert not command.isScheduled()
        assert robot.arm.getGoal() == pytest.approx((1.2, -0.5))
