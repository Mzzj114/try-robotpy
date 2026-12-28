"""Tests for live arm PID/feedforward tuning through SmartDashboard."""

import math
from typing import TYPE_CHECKING

import pytest
from wpilib import SmartDashboard

from constants import ArmConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot


def test_arm_exposes_feedforward_and_mutable_gravity_gains(
    control: "TestController", robot: "Robot"
) -> None:
    """Live tuning can read and update feedforward and gravity gains."""
    with control.run_robot():
        first_ff = robot.arm.getFirstStageFeedforward()
        second_ff = robot.arm.getSecondStageFeedforward()

        assert first_ff.getKs() == pytest.approx(ArmConstants.kFirstStageArmS)
        assert first_ff.getKv() == pytest.approx(ArmConstants.kFirstStageArmV)
        assert second_ff.getKs() == pytest.approx(ArmConstants.kSecondStageArmS)
        assert second_ff.getKv() == pytest.approx(ArmConstants.kSecondStageArmV)

        assert robot.arm.getFirstStageGravityGains() == pytest.approx(
            (
                ArmConstants.kFirstStageArmG1,
                ArmConstants.kFirstStageArmG2,
            )
        )
        assert robot.arm.getSecondStageGravityGain() == pytest.approx(
            ArmConstants.kSecondStageArmG
        )

        robot.arm.setFirstStageGravityGains(0.4, 0.3)
        robot.arm.setSecondStageGravityGain(0.25)

        assert robot.arm.getFirstStageGravityGains() == pytest.approx((0.4, 0.3))
        assert robot.arm.getSecondStageGravityGain() == pytest.approx(0.25)


def test_gravity_gain_edits_are_used_by_control_loop(
    control: "TestController", robot: "Robot"
) -> None:
    """The control loop uses the live gravity gains and exposes its outputs."""
    with control.run_robot():
        robot.arm.getFirstStagePid().setPID(0.0, 0.0, 0.0)
        robot.arm.getSecondStagePid().setPID(0.0, 0.0, 0.0)
        first_ff = robot.arm.getFirstStageFeedforward()
        second_ff = robot.arm.getSecondStageFeedforward()
        first_ff.setKs(0.0)
        first_ff.setKv(0.0)
        second_ff.setKs(0.0)
        second_ff.setKv(0.0)
        robot.arm.setFirstStageGravityGains(0.0, 0.0)
        robot.arm.setSecondStageGravityGain(0.0)

        first_angle, second_angle = robot.arm.getAngles()
        robot.arm.setGoal(first_angle, second_angle)
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        first_pid, first_ff_output, first_voltage = (
            robot.arm.getFirstStageOutputs()
        )
        second_pid, second_ff_output, second_voltage = (
            robot.arm.getSecondStageOutputs()
        )

        assert first_pid == pytest.approx(0.0, abs=1e-9)
        assert second_pid == pytest.approx(0.0, abs=1e-9)
        assert first_ff_output == pytest.approx(0.0, abs=1e-9)
        assert second_ff_output == pytest.approx(0.0, abs=1e-9)
        assert first_voltage == pytest.approx(0.0, abs=1e-9)
        assert second_voltage == pytest.approx(0.0, abs=1e-9)


def test_dashboard_goal_inputs_set_each_joint_goal_in_degrees(
    control: "TestController", robot: "Robot"
) -> None:
    """Editing either goal input moves only that joint's goal."""
    with control.run_robot():
        assert SmartDashboard.containsKey("Arm/First Stage Goal (deg)")
        assert SmartDashboard.containsKey("Arm/Second Stage Goal (deg)")

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        initial_goal = robot.arm.getGoal()

        SmartDashboard.putNumber("Arm/First Stage Goal (deg)", 25.0)
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        goal = robot.arm.getGoal()
        assert goal[0] == pytest.approx(math.radians(25.0))
        assert goal[1] == pytest.approx(initial_goal[1])

        SmartDashboard.putNumber("Arm/Second Stage Goal (deg)", -20.0)
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)
        goal = robot.arm.getGoal()
        assert goal[0] == pytest.approx(math.radians(25.0))
        assert goal[1] == pytest.approx(math.radians(-20.0))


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


def test_dashboard_pid_inputs_update_both_stage_controllers(
    control: "TestController", robot: "Robot"
) -> None:
    """Live PID dashboard edits apply to the matching arm controllers."""
    with control.run_robot():
        SmartDashboard.putNumber("PID/Arm First Stage/P", 2.5)
        SmartDashboard.putNumber("PID/Arm First Stage/I", 0.2)
        SmartDashboard.putNumber("PID/Arm First Stage/D", 0.1)
        SmartDashboard.putNumber("PID/Arm Second Stage/P", 3.5)
        SmartDashboard.putNumber("PID/Arm Second Stage/I", 0.3)
        SmartDashboard.putNumber("PID/Arm Second Stage/D", 0.15)

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        first_pid = robot.arm.getFirstStagePid()
        second_pid = robot.arm.getSecondStagePid()
        assert (first_pid.getP(), first_pid.getI(), first_pid.getD()) == (
            pytest.approx(2.5),
            pytest.approx(0.2),
            pytest.approx(0.1),
        )
        assert (second_pid.getP(), second_pid.getI(), second_pid.getD()) == (
            pytest.approx(3.5),
            pytest.approx(0.3),
            pytest.approx(0.15),
        )


def test_dashboard_ff_inputs_update_feedforward_and_gravity_gains(
    control: "TestController", robot: "Robot"
) -> None:
    """Live FF dashboard edits apply to S/V and two-link gravity gains."""
    with control.run_robot():
        SmartDashboard.putNumber("PID/Arm First Stage FF/S", 0.15)
        SmartDashboard.putNumber("PID/Arm First Stage FF/V", 1.25)
        SmartDashboard.putNumber("PID/Arm First Stage FF/G1", 0.3)
        SmartDashboard.putNumber("PID/Arm First Stage FF/G2", 0.4)
        SmartDashboard.putNumber("PID/Arm Second Stage FF/S", 0.05)
        SmartDashboard.putNumber("PID/Arm Second Stage FF/V", 0.75)
        SmartDashboard.putNumber("PID/Arm Second Stage FF/G", 0.35)

        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        first_ff = robot.arm.getFirstStageFeedforward()
        second_ff = robot.arm.getSecondStageFeedforward()
        assert first_ff.getKs() == pytest.approx(0.15)
        assert first_ff.getKv() == pytest.approx(1.25)
        assert robot.arm.getFirstStageGravityGains() == pytest.approx((0.3, 0.4))
        assert second_ff.getKs() == pytest.approx(0.05)
        assert second_ff.getKv() == pytest.approx(0.75)
        assert robot.arm.getSecondStageGravityGain() == pytest.approx(0.35)


def test_arm_telemetry_includes_tracking_errors(
    control: "TestController", robot: "Robot"
) -> None:
    """Arm telemetry publishes position and velocity tracking errors."""
    with control.run_robot():
        control.step_timing(seconds=0.2, autonomous=False, enabled=True)

        for stage in ("First Stage", "Second Stage"):
            for suffix in ("Error (deg)", "Velocity Error (rad/s)"):
                key = f"Arm/{stage} {suffix}"
                assert SmartDashboard.containsKey(key), key

        setpoint_deg = SmartDashboard.getNumber(
            "Arm/First Stage Setpoint (deg)", math.nan
        )
        angle_deg = SmartDashboard.getNumber(
            "Arm/First Stage Angle (deg)", math.nan
        )
        error_deg = SmartDashboard.getNumber(
            "Arm/First Stage Error (deg)", math.nan
        )
        assert error_deg == pytest.approx(setpoint_deg - angle_deg, abs=1e-6)
