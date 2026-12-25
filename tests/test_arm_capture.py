"""Opt-in, isolated pyfrc recordings. See docs/arm/trajectory-results.md."""

from dataclasses import asdict
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from typing import Any

import pytest
from wpilib.simulation import DriverStationSim, stepTiming

from constants import ArmExperimentConstants as C, Joint
from physics import _ArmSim, screen
from subsystems.arm_experiment import Frame, Move
from subsystems.arm_profile import reserve


def tick(enabled: bool = True) -> None:
    DriverStationSim.setDsAttached(True)
    DriverStationSim.setAutonomous(False)
    DriverStationSim.setEnabled(enabled)
    DriverStationSim.notifyNewData()
    stepTiming(.02)


def summarize(frames: list[Frame], move: Move, i: int, accel: float) -> dict:
    first, last = frames[0], frames[-1]
    samples = [f.sample for f in frames]
    margins = []
    for s in samples:
        q, v = s.q[i], s.v[i]
        lo, hi = q - C.kMinRadians[i], C.kMaxRadians[i] - q
        room = hi if v > 0 else lo if v < 0 else min(lo, hi)
        margins.append(room - reserve(v, C.kStopDelaySeconds, accel))
    complete = last.phase in ("ready", "endpoint_hold") and last.valid
    status = {"fault": "fault", "suppressed": "suppressed"}.get(last.phase, "invalid")
    return dict(
        leg_id=first.leg_id, outbound_id=first.outbound_id, direction=move,
        speed=round(math.degrees(first.target_speed)), label=first.label,
        start_us=round(first.sample.t * 1e6),
        end_us=next((round(f.sample.t * 1e6) for f in frames if f.label == "none"), None),
        final_us=round(last.sample.t * 1e6), phase=last.phase,
        status="completed" if complete else status, fault=last.reason,
        accepted=False, returned=False, samples=len(samples),
        min_deg=math.degrees(min(s.q[i] for s in samples)),
        max_deg=math.degrees(max(s.q[i] for s in samples)),
        peak_dps=math.degrees(max(max(s.peaks.speed) for s in samples)),
        peak_dps2=math.degrees(max(max(s.peaks.accel) for s in samples)),
        margin_deg=math.degrees(min(margins)),
        tracking_deg=math.degrees(max(abs(f.ref.q-f.sample.q[i]) for f in frames)),
        max_age_s=max(s.t-s.sensor_t for s in samples),
        max_request_v=max(abs(f.volts[i]) for f in frames),
    )


def exercise(arm: Any, manifest: dict) -> None:
    from commands.arm_experiment import MoveArmExperiment

    held = dict(forward=False, reverse=False, home=False)
    legs = manifest["legs"]
    i = int(manifest["active"] == "elbow")

    def press(name: Move) -> dict:
        held[name] = True
        command = MoveArmExperiment(arm, name, lambda: held[name])
        command.schedule()
        assert command.isScheduled() and command.accepted
        frames = []
        for _ in range(1000):
            tick()
            frame = arm.lastFrame()
            assert frame.leg_id == len(legs) + 1
            frames.append(frame)
            if frame.phase in ("endpoint_hold", "ready", "fault", "suppressed", "stopped_hold"):
                break
        else:
            pytest.fail("leg exceeded 20 s harness timeout")
        held[name] = False
        tick()
        assert not command.isScheduled()
        frames.append(arm.lastFrame())
        row = summarize(frames, name, i, manifest["screen"]["accel"])
        legs.append(row)
        return row

    for speed in (5, 10, 15):
        manifest["attempted"].append(speed)
        for move in ("forward", "reverse"):
            out = press(move)
            assert out["speed"] == speed
            if out["phase"] == "endpoint_hold":
                back = press("home")
                assert back["outbound_id"] == out["leg_id"]
                out["returned"] = back["phase"] == "ready" and back["status"] == "completed"
                out["accepted"] = out["returned"] and out["status"] == "completed"
            if not out["accepted"]:
                manifest["reason"] = out["fault"] or legs[-1]["fault"] or "incomplete"
                return


def capture(control: Any, robot: Any, active: Joint, path: Path) -> dict:
    path.parent.mkdir(parents=True, exist_ok=True)
    assert not list(path.parent.glob(f"{active}.*")), "use a fresh session"
    assert not (path.parent / "report.json").exists()
    kp = float(os.getenv("ARM_CAPTURE_KP", "1"))
    assert kp in (1., .8)
    qualification = screen(active, kp)
    kv, ka, kg = _ArmSim().truth(active)
    manifest = dict(active=active, screen=asdict(qualification), reason="", closed=False,
                    process=os.getpid(),
                    constants={k: v for k, v in vars(C).items() if k.startswith("k")},
                    truth=dict(kV=kv, kA=ka, kG=kg, kS=0.), attempted=[], legs=[])
    if qualification.accel is None:
        manifest["reason"] = "no cap passed preflight"
    else:
        with control.run_robot():
            assert robot.selectArmExperiment(qualification, path)
            try:
                for _ in range(10):
                    tick()
                assert robot.arm.armExperiment()
                exercise(robot.arm, manifest)
                tick()
            finally:
                for _ in range(3):
                    tick(False)
                assert robot.arm.lastFrame().volts == (0., 0.)
                manifest["closed"] = robot.exitArmExperiment()
        digest = manifest["sha256"] = sha256(path.read_bytes()).hexdigest()
        runs = [r for r in manifest["legs"] if r["label"] != "none"]
        for index, row in enumerate(runs):
            row["id"] = f"{digest}:sysid-test-state-{active}:0:{index}"
    with path.with_suffix(".manifest.json").open("x", encoding="utf8") as file:
        json.dump(manifest, file, indent=2, allow_nan=False)
    return manifest


@pytest.mark.skipif(not os.getenv("ARM_CAPTURE_DIR"), reason="explicit simulation capture only")
@pytest.mark.parametrize("active", ["elbow", "shoulder"])
def test_capture_fixture(control: Any, robot: Any, active: Joint) -> None:
    assert os.getenv("ARM_EXPERIMENT_SIM") == "1"
    folder = Path(os.environ["ARM_CAPTURE_DIR"])
    path = folder / f"{active}.wpilog"
    manifest = capture(control, robot, active, path)
    rows, attempted = manifest["legs"], manifest["attempted"]
    if manifest["screen"]["accel"] is None:
        assert manifest["reason"] and not rows and not attempted
    else:
        assert path.stat().st_size > 0
        assert rows and attempted and manifest["closed"]
    assert not any(row["accepted"] and row["fault"] for row in rows)
    assert attempted == [5, 10, 15][:len(attempted)]
