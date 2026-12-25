"""Exercise the capture process through pyfrc's scheduler and actual plant."""

from dataclasses import replace
import math
from pathlib import Path
from typing import Any

import pytest
import wpilib
from wpiutil import log

from physics import screen


def step(control: Any, enabled: bool = True, seconds: float = .1) -> None:
    control.step_timing(seconds=seconds, autonomous=False, enabled=enabled)


def rows(path: Path) -> list[dict[str, Any]]:
    entries = {}
    result = {}
    for record in log.DataLogReader(str(path)):
        if record.isStart():
            data = record.getStartData()
            entries[data.entry] = data.name, data.type
        elif not record.isFinish() and not record.isSetMetadata():
            name, kind = entries[record.getEntry()]
            if name.startswith("ArmExperiment/"):
                read = {"string": record.getString, "double": record.getDouble,
                        "boolean": record.getBoolean, "int64": record.getInteger}
                result.setdefault(record.getTimestamp(), {})[name.split("/")[-1]] = read[kind]()
    return list(result.values())


def test_sim_only(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.delenv("ARM_EXPERIMENT_SIM", raising=False)
    with control.run_robot():
        monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
        path = tmp_path / "ordinary.wpilog"
        assert not robot.selectArmExperiment(screen("elbow"), path)
        assert not robot.arm.armExperiment()
        assert not robot.arm.requestMove("forward")
        assert robot.arm.lastFrame() is None and not path.exists()


def test_interlocks(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    qualification = screen("elbow")
    path = tmp_path / "fixture.wpilog"
    with control.run_robot():
        arm = robot.arm
        assert not hasattr(robot, "debug")
        assert robot.swerve.getDefaultCommand() is None
        with monkeypatch.context() as hardware:
            hardware.setattr(wpilib.RobotBase, "isSimulation", lambda: False)
            assert not robot.selectArmExperiment(qualification, path)
        assert not robot.selectArmExperiment(replace(qualification, accel=None), path)
        assert not robot.selectArmExperiment(replace(qualification, trials=()), path)
        assert not path.exists()
        step(control)
        assert not robot.selectArmExperiment(qualification, path)
        step(control, False)
        assert robot.selectArmExperiment(qualification, path)
        assert not robot.selectArmExperiment(qualification, path)
        assert not arm.armExperiment()
        gain = arm.getFirstStagePid().getP()
        goal = arm.getGoal()
        arm.setGoal(1., 2.)
        for key in ("Arm/First Stage Goal (deg)", "Arm/Second Stage Goal (deg)", "PID/Arm First Stage/P"):
            wpilib.SmartDashboard.putNumber(key, 123.)
        step(control)
        assert not robot.exitArmExperiment()
        assert arm.armExperiment()
        assert arm.requestMove("forward")
        step(control)
        assert all(m.get() == 0 for m in arm.getFirstStageMotors())
        speeds = robot.swerve.getDesiredChassisSpeeds()
        assert (speeds.vx, speeds.vy, speeds.omega) == (0., 0., 0.)
        step(control, False)
        assert arm.getGoal() == goal and arm.getFirstStagePid().getP() == gain
        step(control)
        assert not arm.armExperiment()  # direct request still down
        arm.releaseMove()
        assert arm.armExperiment()
        step(control, False)
        assert robot.exitArmExperiment()
        step(control, False)
        assert arm.getGoal() == pytest.approx(arm.getAngles())
        assert arm.getFirstStagePid().getP() == gain
        wpilib.SmartDashboard.putNumber("Arm/First Stage Goal (deg)", 80.)
        wpilib.SmartDashboard.putNumber("PID/Arm First Stage/P", 2.)
        step(control, False)
        assert arm.getGoal()[0] == pytest.approx(math.radians(80))
        assert arm.getFirstStagePid().getP() == 2.


def test_no_restart(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    path = tmp_path / "restart.wpilog"
    with control.run_robot():
        assert robot.selectArmExperiment(screen("shoulder"), path)
        from commands.arm_experiment import MoveArmExperiment
        arm = robot.arm
        held = True
        command = MoveArmExperiment(arm, "reverse", lambda: held)
        step(control)
        assert arm.armExperiment()
        command.schedule()
        assert command.isScheduled() and arm in command.getRequirements()
        step(control)
        assert arm.lastFrame().label == "quasistatic-reverse"
        assert all(m.get() == 0 for m in arm.getSecondStageMotors())
        step(control, False)
        assert not command.isScheduled()
        assert all(m.get() == 0 for m in arm.getFirstStageMotors())
        step(control)
        command.schedule()
        step(control)
        assert arm.lastFrame().label == "none"
        assert not arm.armExperiment()
        held = False
        step(control)
        assert arm.armExperiment()
        held = True
        command.schedule()
        step(control)
        assert arm.lastFrame().label == "quasistatic-reverse"
        held = False
        step(control, seconds=1.1)
        assert not command.isScheduled() and arm.lastFrame().phase == "stopped_hold"
        step(control, False)
        assert robot.exitArmExperiment()
        assert any(r["leg-disposition"] == "suppressed" and r["leg-id"] == 1 for r in rows(path))


def test_rejected_button_blocks_rearm(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    from commands.arm_experiment import MoveArmExperiment

    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    with control.run_robot():
        assert robot.selectArmExperiment(screen("elbow"), tmp_path / "buttons.wpilog")
        arm = robot.arm
        forward = reverse = False
        out = MoveArmExperiment(arm, "forward", lambda: forward)
        back = MoveArmExperiment(arm, "reverse", lambda: reverse)
        step(control)
        assert arm.armExperiment()
        forward = True
        out.schedule()
        step(control)
        assert arm.lastFrame().label == "quasistatic-forward"
        reverse = True
        back.schedule()
        step(control)
        assert not out.isScheduled() and not back.isScheduled()
        step(control, False)
        forward = False
        step(control)
        assert not arm.armExperiment()
        back.schedule()
        step(control)
        assert not back.isScheduled() and arm.lastFrame().label == "none"
        reverse = False
        step(control)
        assert arm.armExperiment()
        reverse = True
        back.schedule()
        step(control)
        assert arm.lastFrame().label == "quasistatic-reverse"
        reverse = False
        step(control, False)
        assert robot.exitArmExperiment()


def test_physics_alignment(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    path = tmp_path / "roundtrip.wpilog"
    with control.run_robot():
        assert robot.selectArmExperiment(screen("elbow"), path)
        from commands.arm_experiment import MoveArmExperiment
        arm = robot.arm
        plant = robot._simulationPeriodic.__self__.engine._arm_sim
        advance = plant.update
        intervals = {}

        def observe(a: float, b: float, dt: float) -> None:
            frame = arm.lastFrame()
            if frame and frame.sample.enabled:
                assert frame.sample.t not in intervals
                intervals[frame.sample.t] = (a, b, plant.theta1, plant.theta2, plant.omega1, plant.omega2)
            advance(a, b, dt)

        monkeypatch.setattr(plant, "update", observe)
        step(control)
        assert arm.armExperiment()
        forward = home = False
        out = MoveArmExperiment(arm, "forward", lambda: forward)
        back = MoveArmExperiment(arm, "home", lambda: home)
        forward = True
        out.schedule()
        step(control)
        out.cancel()
        step(control, seconds=1.1)
        assert arm.lastFrame().phase == "stopped_hold", arm.lastFrame()
        out.schedule()
        step(control)
        assert arm.lastFrame().phase == "stopped_hold"
        forward = False
        step(control)
        home = True
        back.schedule()
        step(control, seconds=3.1)
        assert arm.lastFrame().phase == "ready", arm.lastFrame()
        home = False
        step(control)
        forward = True
        out.schedule()
        step(control, seconds=10.1)
        assert arm.lastFrame().phase == "endpoint_hold", arm.lastFrame()
        assert arm.lastFrame().valid
        forward = False
        step(control)
        assert not out.isScheduled()
        home = True
        back.schedule()
        step(control, seconds=10.1)
        assert arm.lastFrame().phase == "ready" and arm.lastFrame().valid
        home = False
        step(control)
        step(control, False)
        assert robot.exitArmExperiment()
    data = rows(path)
    assert [r for r in data if r["leg-id"] == 4][-1]["leg-disposition"] == "completed"
    assert any(r["outbound-id"] == 3 for r in data)
    enabled = [r for r in data if r["enabled"]]
    assert len(enabled) == len(intervals) > 1000
    for r in enabled:
        assert tuple(r[k] for k in ("applied-shoulder", "applied-elbow", "raw-q-shoulder",
                                    "raw-q-elbow", "raw-v-shoulder", "raw-v-elbow")) == pytest.approx(
            intervals[r["sample-time"]], abs=3e-7)
    assert all(b["sample-time"] - a["sample-time"] == pytest.approx(.02)
               for a, b in zip(enabled, enabled[1:]))


def test_peak_and_limited_input(control: Any, robot: Any, monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    path = tmp_path / "fault.wpilog"
    with control.run_robot():
        assert robot.selectArmExperiment(screen("elbow"), path)
        step(control)
        arm = robot.arm
        assert arm.armExperiment()
        assert arm.requestMove("reverse")
        plant = robot._simulationPeriodic.__self__.engine._arm_sim
        # A brief velocity perturbation decays inside one interval. Its peak
        # acceleration is invisible in the 20 ms encoder difference.
        plant.omega2 += .003
        step(control)
        assert arm.lastFrame().reason == "acceleration"
        write = arm._setVoltages

        def inject_once(a: float, b: float) -> None:
            write(a, 30.)
            monkeypatch.setattr(arm, "_setVoltages", write)

        monkeypatch.setattr(arm, "_setVoltages", inject_once)
        step(control)
        assert arm.lastFrame().phase == "suppressed"
        step(control, False)
        assert robot.exitArmExperiment()
    data = rows(path)
    assert any(r["peak-accel-elbow"] >= 1 and r["reason"] == "acceleration" for r in data)
    assert any(r["applied-elbow"] == 12 and abs(r["requested-elbow"]) < 1 for r in data)


@pytest.mark.parametrize("missing", [False, True])
def test_bad_interval(tmp_path: Path, missing: bool, monkeypatch: pytest.MonkeyPatch) -> None:
    from constants import Peaks
    from subsystems.arm_experiment_sim import SimSession

    path = tmp_path / "bad-interval.wpilog"
    monkeypatch.delenv("ARM_EXPERIMENT_SIM", raising=False)
    with pytest.raises(RuntimeError):
        SimSession(screen("elbow"), path)
    assert not path.exists()
    monkeypatch.setenv("ARM_EXPERIMENT_SIM", "1")
    session = SimSession(screen("elbow"), path)
    home = (math.pi / 2, math.pi)
    zero = (0., 0.)
    rest = Peaks(zero, zero, False)
    session.observe(.02, True, rest)
    session.tick(.025, home, zero, True)
    assert session.controller.arm(session.last.sample)
    session.applied_input(zero, True)
    session.observe(.04, True, rest)
    volts = session.tick(.045, home, zero, True)
    if not missing:
        session.applied_input(volts, True)
        session.applied_input(volts, True)
        session.applied_input((0., .01), True)
    session.observe(.06, True, rest)
    assert session.tick(.065, home, zero, True) == zero
    assert session.last.reason == "authority" and session.last.phase == "suppressed"
    session.applied_input(zero, True)
    assert session.log.close()
    assert len(rows(path)) == (2 if missing else 3)
