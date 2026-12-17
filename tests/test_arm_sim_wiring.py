"""Simulation-backed contract tests for the arm subsystem.

Test arm model behavior lives in test_arm_model.py. This file checks the
subsystem contract: relative encoder readings map directly to joint
coordinates, goals are clamped and observable, and goTo has clear lifecycle
behavior.

The arm joints are read from the Spark MAX relative encoders on the first
motor of each stage. Simulation writes joint radians and rad/s directly to
SparkRelativeEncoderSim instances for those motors. The independent gearing
constant below keeps expectations separate from the production conversion
factors these tests verify.
"""

import math
from typing import TYPE_CHECKING

import pytest
import rev
from wpilib import SmartDashboard

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


_ARM_MOTOR_TO_JOINT_RATIO = 1.0 / 60.0


def _first_stage_encoder_sim(robot: "Robot") -> rev.SparkRelativeEncoderSim:
    """Return the simulated relative encoder on the first-stage lead motor."""
    return rev.SparkRelativeEncoderSim(robot.arm.getFirstStageMotors()[0])


def _second_stage_encoder_sim(robot: "Robot") -> rev.SparkRelativeEncoderSim:
    """Return the simulated relative encoder on the second-stage lead motor."""
    return rev.SparkRelativeEncoderSim(robot.arm.getSecondStageMotors()[0])


def _write_joint_sensors(
    robot: "Robot",
    first_angle: float,
    second_angle: float,
    first_velocity: float = 0.0,
    second_velocity: float = 0.0,
) -> None:
    """Inject joint positions and velocities through the lead motor sims.

    :param first_angle: theta1 in radians from horizontal, CCW positive.
    :param second_angle: theta2 in radians relative to link 1.
    :param first_velocity: theta1 rate in rad/s.
    :param second_velocity: theta2 rate in rad/s.
    """
    first = _first_stage_encoder_sim(robot)
    second = _second_stage_encoder_sim(robot)
    first.setPosition(first_angle)
    first.setVelocity(first_velocity)
    second.setPosition(second_angle)
    second.setVelocity(second_velocity)


@pytest.fixture
def stale_startup_encoder_reads(
    monkeypatch: pytest.MonkeyPatch,
) -> dict[str, bool]:
    """Make encoder position reads look stale during robot initialization."""
    original_get_position = rev.SparkRelativeEncoder.getPosition
    state = {"stale": True}

    def get_position(encoder: rev.SparkRelativeEncoder) -> float:
        if state["stale"]:
            return 0.0
        return original_get_position(encoder)

    monkeypatch.setattr(rev.SparkRelativeEncoder, "getPosition", get_position)
    return state


def test_startup_goal_uses_home_pose_even_if_encoder_readback_lags(
    stale_startup_encoder_reads: dict[str, bool],
    robot: "Robot",
    control: "TestController",
) -> None:
    """Startup state and dashboard goals do not depend on an immediate readback."""
    with control.run_robot():
        stale_startup_encoder_reads["stale"] = False
        home = (ArmConstants.kFirstStageHomeAngle, ArmConstants.kSecondStageHomeAngle)

        assert robot.arm.getGoal() == pytest.approx(home)
        assert SmartDashboard.getNumber(
            "Arm/First Stage Goal (deg)", math.nan
        ) == pytest.approx(math.degrees(home[0]))
        assert SmartDashboard.getNumber(
            "Arm/Second Stage Goal (deg)", math.nan
        ) == pytest.approx(math.degrees(home[1]))


def test_home_pose_seeds_encoders_and_configures_factors(
    control: "TestController", robot: "Robot"
) -> None:
    """Startup seeds both lead encoders at home with 1/60 joint factors."""
    expected_position_factor = 2.0 * math.pi * _ARM_MOTOR_TO_JOINT_RATIO
    expected_velocity_factor = expected_position_factor / 60.0
    home = (ArmConstants.kFirstStageHomeAngle, ArmConstants.kSecondStageHomeAngle)

    with control.run_robot():
        for encoder_sim in (
            _first_stage_encoder_sim(robot),
            _second_stage_encoder_sim(robot),
        ):
            assert encoder_sim.getPositionConversionFactor() == pytest.approx(
                expected_position_factor
            )
            assert encoder_sim.getVelocityConversionFactor() == pytest.approx(
                expected_velocity_factor
            )

        assert home == pytest.approx((math.pi / 2.0, math.pi))
        assert robot.arm.getAngles() == pytest.approx(home)
        assert robot.arm.getVelocities() == pytest.approx((0.0, 0.0), abs=1e-9)
        assert robot.arm.getGoal() == pytest.approx(home)


def test_first_motor_in_each_stage_is_the_encoder_source(
    control: "TestController", robot: "Robot"
) -> None:
    """Non-lead stage motors cannot affect the reported joint state."""
    with control.run_robot():
        first_stage_angle = math.radians(135.0)
        second_stage_angle = math.radians(-135.0)
        _write_joint_sensors(
            robot,
            first_stage_angle,
            second_stage_angle,
            first_velocity=0.75,
            second_velocity=-0.25,
        )

        for motor in robot.arm.getFirstStageMotors()[1:]:
            motor_sim = rev.SparkRelativeEncoderSim(motor)
            motor_sim.setPosition(10.0)
            motor_sim.setVelocity(5.0)
        for motor in robot.arm.getSecondStageMotors()[1:]:
            motor_sim = rev.SparkRelativeEncoderSim(motor)
            motor_sim.setPosition(-10.0)
            motor_sim.setVelocity(-5.0)

        assert robot.arm.getAngles() == pytest.approx(
            (first_stage_angle, second_stage_angle)
        )
        assert robot.arm.getVelocities() == pytest.approx((0.75, -0.25))


def test_relative_encoders_report_continuous_multi_turn_angles(
    control: "TestController", robot: "Robot"
) -> None:
    """Joint angles are continuous across full turns without wrapping."""
    first_angle = 3.0 * 2.0 * math.pi + 0.4
    second_angle = -2.0 * 2.0 * math.pi - 0.3

    with control.run_robot():
        _write_joint_sensors(robot, first_angle, second_angle)

        assert robot.arm.getAngles() == pytest.approx((first_angle, second_angle))


def test_physics_publishes_joint_velocity_to_relative_encoders(
    control: "TestController", robot: "Robot"
) -> None:
    """An enabled physics step writes both joint rates back to the encoders."""
    with control.run_robot():
        robot.arm.setGoal(math.radians(60.0), math.radians(150.0))
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        first_velocity, second_velocity = robot.arm.getVelocities()

        assert abs(first_velocity) > 1e-4
        assert abs(second_velocity) > 1e-4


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
            (0.8, ArmConstants.kSecondStageMinAngle - 1.0),
            (0.8, ArmConstants.kSecondStageMinAngle),
        ),
        (
            (0.8, ArmConstants.kSecondStageMaxAngle + 1.0),
            (0.8, ArmConstants.kSecondStageMaxAngle),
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

        in_range = (0.8, -0.3)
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
    goal = (0.8, -0.2)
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
    target = (math.radians(85.0), math.radians(185.0))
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

        requested = (0.8, -0.2)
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
        command = robot.arm.goTo(0.8, 0.0)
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
