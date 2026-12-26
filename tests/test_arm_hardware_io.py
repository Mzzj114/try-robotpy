"""Dedicated startup and operator interface, using pyfrc only."""
import json
from pathlib import Path
from typing import Any

import pytest
import wpilib

from constants import ArmConstants


def test_dedicated(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(ArmConstants, "kHardwareSysId", True)
    with control.run_robot():
        control.step_timing(seconds=.2, enabled=False, autonomous=False)
        assert not hasattr(robot, "swerve") and not hasattr(robot, "debug")
        assert not hasattr(robot.arm, "_grabbermotor")
        io = robot.arm.hardware
        assert len(io.motors) == 6
        assert not io.session.fault, io.session.fault
        assert not io.session.armed
        layout = json.loads(Path("elastic-layout.json").read_text())
        widgets = next(tab for tab in layout["tabs"] if tab["name"] == "Arm SysId")
        commands = []
        for widget in widgets["grid_layout"]["containers"]:
            topic = widget["properties"]["topic"].removeprefix("/SmartDashboard/")
            if widget["type"] == "Command":
                commands.append(topic)
                assert wpilib.SmartDashboard.getData(topic) is not None
            else:
                assert wpilib.SmartDashboard.containsKey(topic)
        assert len(set(commands)) == 4
        assert wpilib.SmartDashboard.getData("Arm SysId/Confirm Home and Restraint").runsWhenDisabled()
        assert not wpilib.SmartDashboard.getData("Arm SysId/Start Arm Characterization").runsWhenDisabled()
        from wpilib.simulation import DriverStationSim
        DriverStationSim.setJoystickButtonCount(0, 10)
        DriverStationSim.setJoystickPOVCount(0, 1)
        DriverStationSim.setJoystickPOV(0, 0, -1)
        control.step_timing(seconds=.2, enabled=False, autonomous=False)
        wpilib.SmartDashboard.getEntry("Arm SysId/Select Elbow/running").setBoolean(True)
        control.step_timing(seconds=.2, enabled=False, autonomous=False)
        assert io.session.joint == "elbow", (io.problem, io.session.message)
        control.step_timing(seconds=1., enabled=False, autonomous=False)
        wpilib.SmartDashboard.getEntry("Arm SysId/Confirm Home and Restraint/running").setBoolean(True)
        control.step_timing(seconds=1.2, enabled=False, autonomous=False)
        assert io.session.confirmed, io.session.message
        wpilib.SmartDashboard.getEntry("Arm SysId/Select Shoulder/running").setBoolean(True)
        control.step_timing(seconds=.2, enabled=True, autonomous=False)
        assert io.session.joint == "elbow"
        control.step_timing(seconds=.2, enabled=True, autonomous=True)
        assert all(m.get() == 0 for m in io.motors)
        assert not io.session.armed


def test_config_failure(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    from subsystems import arm_hardware_io

    def failed_configuration(*args: Any) -> str:
        raise RuntimeError("brake readback failed")

    monkeypatch.setattr(ArmConstants, "kHardwareSysId", True)
    monkeypatch.setattr(arm_hardware_io, "configure", failed_configuration)
    with control.run_robot():
        control.step_timing(seconds=.2, enabled=True, autonomous=False)
        io = robot.arm.hardware
        assert "brake readback" in io.session.fault
        assert not hasattr(robot, "swerve") and not hasattr(robot, "debug")
        assert len(io.motors) == 6 and all(m.get() == 0 for m in io.motors)


def test_expired_action() -> None:
    from subsystems.arm_hardware_io import Requests
    requests = Requests()
    requests.submit("confirm", "disabled", 1.)
    assert not requests.take("teleop", 1.02)
    requests.submit("arm", "teleop", 2.)
    assert not requests.take("teleop", 2.1)
    requests.submit("elbow", "disabled", 3.)
    requests.submit("confirm", "disabled", 3.01)
    assert not requests.take("disabled", 3.02)
    requests.submit("arm", "teleop", 4.)
    assert requests.take("teleop", 4.02) == "arm"
    assert not requests.take("teleop", 4.03)


def test_enable_generation() -> None:
    from subsystems.arm_hardware_io import Requests
    requests = Requests()
    requests.submit("arm", "teleop", 1.)
    requests.boundary(1.005)
    requests.boundary(1.01)
    assert not requests.take("teleop", 1.02)
    requests.submit("arm", "teleop", 1.)  # delayed dashboard callback
    assert not requests.take("teleop", 1.02)
    requests.submit("arm", "teleop", 1.015)
    assert requests.take("teleop", 1.03) == "arm"


def test_stop_error_is_visible(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    import rev
    from unittest.mock import Mock

    monkeypatch.setattr(ArmConstants, "kHardwareSysId", True)
    with control.run_robot():
        io = robot.arm.hardware
        motors = [Mock() for _ in range(6)]
        for i, m in enumerate(motors):
            m.getDeviceId.return_value = i+4
            m.getLastError.return_value = rev.REVLibError.kOk
        motors[2].getLastError.return_value = rev.REVLibError.kError
        monkeypatch.setattr(io, "motors", motors)
        monkeypatch.setattr(io, "_tick", Mock(side_effect=OSError("lost readings")))
        io.periodic()
        io.publish()
        assert all(m.stopMotor.called for m in motors)
        fault = wpilib.SmartDashboard.getString("Arm SysId/Fault", "")
        assert "DISABLE" in fault and "6" in fault


def test_ready_display(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    from unittest.mock import Mock
    monkeypatch.setattr(ArmConstants, "kHardwareSysId", True)
    with control.run_robot():
        io = robot.arm.hardware
        io.sim = False
        io.blockers = {"elbow": ""}
        io.session.joint = "elbow"
        io.session.profile = Mock()
        io.session._verified = True
        io.log = Mock(healthy=True, error="", folder="test")
        io.publish()
        assert wpilib.SmartDashboard.getString("Arm SysId/Blockers", "") == "Clear"


def test_conflict(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(ArmConstants, "kHardwareSysId", True)
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    with control.run_robot():
        control.step_timing(seconds=.2, enabled=True, autonomous=False)
        assert robot.arm.hardware.session.fault
        assert not hasattr(robot, "swerve") and not hasattr(robot, "debug")
        assert all(m.get() == 0 for m in robot.arm.hardware.motors)
