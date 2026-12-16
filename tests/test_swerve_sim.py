"""Simulation-backed contract tests for the swerve drivetrain.

These run the real robot code under pyfrc's simulated HAL, exercising the
Spark MAX / CANcoder / NavX wrappers without physical hardware. Physics
support in physics.py makes odometry and the gyro track commanded motion.
"""

import json
import math
from pathlib import Path
from typing import TYPE_CHECKING, Any

import pytest
import wpilib.simulation
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import ChassisSpeeds, SwerveModuleState

from constants import AutoConstants, DriveConstants

if TYPE_CHECKING:
    from pyfrc.test_support.controller import TestController
    from robot import Robot

_ROOT = Path(__file__).resolve().parents[1]
_AUTO_DIR = _ROOT / "deploy" / "pathplanner" / "autos"
_PATH_DIR = _ROOT / "deploy" / "pathplanner" / "paths"


def _point_module_forward(module, control: "TestController") -> None:
    """Force the module's wheel to point forward (0 rad).

    The CANcoder reports ``wheel_angle + angular_offset`` (see ``physics.py``),
    so wheel-forward corresponds to a raw position equal to the module's
    angular offset, not 0. Phoenix only publishes the written value to the
    StatusSignal after a sim tick; step while disabled so physics.py (which
    runs only when enabled) does not overwrite it.
    """
    offset_rotations = module.get_angular_offset().radians() / (2.0 * math.pi)
    coder_sim = module.get_can_coder().sim_state
    coder_sim.set_raw_position(offset_rotations)
    coder_sim.set_velocity(0.0)
    control.step_timing(seconds=0.05, autonomous=False, enabled=False)


def _find_first_command(
    node: Any, command_type: str
) -> dict[str, Any] | None:
    """Depth-first search for the first command of ``command_type``."""
    if isinstance(node, dict):
        if node.get("type") == command_type:
            return node
        for value in node.values():
            found = _find_first_command(value, command_type)
            if found is not None:
                return found
    elif isinstance(node, list):
        for value in node:
            found = _find_first_command(value, command_type)
            if found is not None:
                return found
    return None


def _first_path_of_selected_auto() -> dict[str, Any]:
    """Load and return the first path used by the configured auto."""
    auto_path = _AUTO_DIR / f"{AutoConstants.kAutoName}.auto"
    auto_data = json.loads(auto_path.read_text(encoding="utf-8"))
    path_command = _find_first_command(auto_data["command"], "path")
    assert path_command is not None, "selected auto has no path command"
    path_name = path_command["data"]["pathName"]
    path_file = _PATH_DIR / f"{path_name}.path"
    return json.loads(path_file.read_text(encoding="utf-8"))


def test_get_rotation2d_negates_navx_clockwise_yaw(
    control: "TestController", robot: "Robot"
) -> None:
    """NavX yaw is clockwise-positive; the robot must report CCW-positive."""
    with control.run_robot():
        gyro_sim = wpilib.simulation.SimDeviceSim(
            "navX-Sensor", robot.swerve.getGyro().getPort()
        )
        gyro_sim.getDouble("Yaw").set(90.0)
        control.step_timing(seconds=0.5, autonomous=False, enabled=False)

        assert robot.swerve.getRotation2d().degrees() == pytest.approx(
            -90.0, abs=0.1
        )


def test_set_desired_state_takes_shortest_path(
    control: "TestController", robot: "Robot"
) -> None:
    """A target 179 degrees away reverses the wheel instead of steering 179."""
    with control.run_robot():
        module = robot.swerve.getModules()[0]
        _point_module_forward(module, control)

        module.setDesiredState(
            SwerveModuleState(1.0, Rotation2d.fromDegrees(179.0))
        )

        commanded = module.getCommandedState()
        assert commanded.angle.degrees() == pytest.approx(-1.0, abs=1e-6)
        assert commanded.speed == pytest.approx(
            -math.cos(math.radians(1.0))
        )
        # The reversed command must still point along the requested line.
        assert (
            commanded.angle + Rotation2d(math.pi)
        ).degrees() == pytest.approx(179.0, abs=1e-6)


def test_set_desired_state_scales_speed_by_cosine(
    control: "TestController", robot: "Robot"
) -> None:
    """A 60 degree steering error reduces drive speed to 50 percent."""
    with control.run_robot():
        module = robot.swerve.getModules()[0]
        _point_module_forward(module, control)

        module.setDesiredState(
            SwerveModuleState(1.0, Rotation2d.fromDegrees(60.0))
        )

        commanded = module.getCommandedState()
        assert commanded.angle.degrees() == pytest.approx(60.0, abs=1e-6)
        assert commanded.speed == pytest.approx(0.5, abs=1e-6)


def test_drive_robot_relative_points_every_wheel_forward(
    control: "TestController", robot: "Robot"
) -> None:
    """A chassis forward command becomes forward wheel commands on all four."""
    with control.run_robot():
        modules = robot.swerve.getModules()
        for module in modules:
            _point_module_forward(module, control)
        robot.swerve.driveRobotRelative(ChassisSpeeds(1.0, 0.0, 0.0))

        for module in modules:
            commanded = module.getCommandedState()
            assert commanded.angle.degrees() == pytest.approx(0.0, abs=1e-6)
            assert commanded.speed == pytest.approx(1.0)


def test_drive_robot_relative_caps_every_wheel_to_max_speed(
    control: "TestController", robot: "Robot"
) -> None:
    """An over-speed chassis command is desaturated before reaching modules."""
    with control.run_robot():
        modules = robot.swerve.getModules()
        for module in modules:
            _point_module_forward(module, control)
        too_fast = ChassisSpeeds(
            DriveConstants.kMaxSpeedMetersPerSecond * 3.0, 0.0, 0.0
        )
        robot.swerve.driveRobotRelative(too_fast)

        for module in modules:
            commanded = module.getCommandedState()
            assert commanded.speed > 0.0
            assert commanded.speed <= DriveConstants.kMaxSpeedMetersPerSecond + 1e-9
            assert commanded.angle.degrees() == pytest.approx(0.0, abs=1e-6)


def test_odometry_follows_physics_forward(
    control: "TestController", robot: "Robot"
) -> None:
    """A full-forward stick drives the robot straight along +x."""
    with control.run_robot():
        robot.swerve.resetPose(Pose2d())
        controller_sim = wpilib.simulation.XboxControllerSim(
            robot.driver_controller.getHID()
        )
        controller_sim.setLeftY(-1.0)
        controller_sim.setLeftX(0.0)
        controller_sim.setRightX(0.0)

        control.step_timing(seconds=1.0, autonomous=False, enabled=True)

        pose = robot.swerve.getPose()
        assert pose.x > 0.0
        assert abs(pose.y) <= 0.05 * pose.x
        assert abs(pose.rotation().radians()) <= math.radians(2.0)


def test_odometry_follows_physics_rotation(
    control: "TestController", robot: "Robot"
) -> None:
    """A full-left rotation stick spins the robot CCW (positive heading)."""
    with control.run_robot():
        robot.swerve.resetPose(Pose2d())
        controller_sim = wpilib.simulation.XboxControllerSim(
            robot.driver_controller.getHID()
        )
        controller_sim.setLeftY(0.0)
        controller_sim.setLeftX(0.0)
        controller_sim.setRightX(-1.0)

        control.step_timing(seconds=0.5, autonomous=False, enabled=True)

        heading = robot.swerve.getPose().rotation().degrees()
        assert 0.0 < heading < 180.0


def test_autonomous_resets_odometry_to_first_path_start(
    control: "TestController", robot: "Robot"
) -> None:
    """Entering auto resets odometry to the selected path's starting pose."""
    path = _first_path_of_selected_auto()
    first_waypoint = path["waypoints"][0]["anchor"]
    start_translation = Translation2d(first_waypoint["x"], first_waypoint["y"])
    start_rotation = Rotation2d.fromDegrees(
        path["idealStartingState"]["rotation"]
    )

    with control.run_robot():
        robot.swerve.resetPose(Pose2d(5.0, 5.0, Rotation2d.fromDegrees(180.0)))
        elapsed = 0.2
        control.step_timing(seconds=elapsed, autonomous=True, enabled=True)

        pose = robot.swerve.getPose()
        max_speed = path["globalConstraints"]["maxVelocity"]
        distance_from_start = pose.translation().distance(start_translation)
        assert distance_from_start <= max_speed * elapsed + 0.05

        max_angular_speed_deg = path["globalConstraints"]["maxAngularVelocity"]
        heading_error = pose.rotation().radians() - start_rotation.radians()
        heading_error = math.atan2(math.sin(heading_error), math.cos(heading_error))
        assert abs(heading_error) <= math.radians(
            max_angular_speed_deg * elapsed
        ) + math.radians(1.0)


def test_autonomous_moves_along_first_path_tangent(
    control: "TestController", robot: "Robot"
) -> None:
    """Autonomous must produce motion along the first path's initial tangent."""
    path = _first_path_of_selected_auto()
    first_waypoint = path["waypoints"][0]
    start = first_waypoint["anchor"]
    next_control = first_waypoint.get("nextControl")
    if next_control is None:
        next_control = path["waypoints"][1]["anchor"]
    tangent = Translation2d(
        next_control["x"] - start["x"], next_control["y"] - start["y"]
    )

    with control.run_robot():
        start_pose = Pose2d(
            start["x"],
            start["y"],
            Rotation2d.fromDegrees(path["idealStartingState"]["rotation"]),
        )
        robot.swerve.resetPose(start_pose)
        control.step_timing(seconds=1.0, autonomous=True, enabled=True)

        pose = robot.swerve.getPose()
        displacement = Translation2d(
            pose.x - start["x"], pose.y - start["y"]
        )
        assert displacement.norm() > 1e-3
        assert displacement.dot(tangent) > 0.0
