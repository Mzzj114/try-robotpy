"""Hardware workflow with synthetic six-controller observations only."""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
from typing import Any

import pytest

from constants import Joint
from physics import _ArmSim
from subsystems.arm_hardware import (
    Controls, HardwareProfile, HardwareSession, Motor, Observation, PROFILES,
)
from subsystems.arm_experiment import HOME, ZERO


def profile(joint: Joint) -> HardwareProfile:
    elbow = joint == "elbow"
    return HardwareProfile(
        joint=joint, build="test rig", fixture="test fixture", protection="test support",
        stopping="test stops", electrical="test limits", peaks="test instrument",
        timing="test timestamps", firmware="test", current_a=15, voltage_v=1.,
        slew_vps=10., agreement_v=.04, min_bus_v=9., delay_s=.04, extra_age_s=.001,
        uncertainty_rad=math.radians(1), resolution_rps=math.radians(.01),
        accel=math.radians(2.5 if elbow else 10), kp=1., kv=1.025,
        ka=.00232 if elbow else .0184, kg=.0855 if elbow else .369,
    )


class Desk:
    def __init__(self, joint: Joint = "elbow", qualified: bool = True) -> None:
        self.joint = joint
        self.s = HardwareSession({joint: profile(joint)} if qualified else {})
        self.n = 0
        self.teleop = False
        self.plant = _ArmSim()
        self.plant.select_fixture(joint)
        self.u = ZERO
        self.step(joint)

    def step(self, action: str = "", buttons: tuple[str, ...] = (),
             bad: dict | None = None, **kwargs: Any) -> tuple[float, float]:
        self.n += 1
        if self.teleop:
            self.plant.update(*self.u, .02)
        motors = []
        for i, (q, v) in enumerate(((self.plant.theta1, self.plant.omega1),
                                     (self.plant.theta2, self.plant.omega2))):
            motors.extend([Motor(q-HOME[i], v, self.u[i]/12, 12., 1.)] * 3)
        if bad:
            motors[5] = replace(motors[5], **bad)
        t = self.n*.02
        obs = Observation(t, t-.013, tuple(motors))
        self.u = self.s.tick(obs, Controls("teleop" if self.teleop else "disabled",
                                           action, buttons, **kwargs))
        return self.u

    def wait(self) -> None:
        for _ in range(52):
            self.step()

    def confirm(self) -> None:
        self.wait()
        self.step("confirm")
        assert self.s.confirmed
        self.wait()
        self.teleop = True
        self.wait()

    def arm(self) -> None:
        self.confirm()
        self.step("arm")
        assert self.s.armed, self.s.message


def test_inspection() -> None:
    assert not PROFILES
    d = Desk(qualified=False)
    d.confirm()
    assert d.step("arm") == ZERO
    assert d.step(buttons=("forward",)) == ZERO
    assert not d.s.armed
    p = profile("elbow")
    for bad in (dict(peaks=""), dict(current_a=0), dict(delay_s=.01), dict(kp=math.nan),
                dict(voltage_v=2), dict(resolution_rps=1.), dict(agreement_v=1.)):
        assert replace(p, **bad).blockers()


def test_handoff() -> None:
    d = Desk()
    d.step("confirm")
    assert not d.s.confirmed
    d.wait()
    d.step("confirm")
    d.teleop = True
    d.wait()
    assert d.step("arm") == ZERO and not d.s.armed
    d = Desk()
    d.confirm()
    d.step("shoulder")
    assert d.s.joint == "elbow"
    d.step("arm", ("forward",))
    assert not d.s.armed
    d.step()
    d.step("arm")
    assert d.s.armed
    d.teleop = False
    assert d.step() == ZERO
    assert not d.s.confirmed and not d.s.armed
    d.teleop = True
    assert d.step("arm", ("forward",)) == ZERO


@pytest.mark.parametrize("failure", [
    dict(connected=False), dict(healthy=False), dict(bad=dict(bus=0.)),
    dict(bad=dict(current=16.)), dict(bad=dict(duty=.1)), dict(bad=dict(q=.1)),
    dict(bad=dict(v=math.nan)), dict(bad=dict(v=.1)),
])
def test_reject(failure: dict) -> None:
    d = Desk()
    d.arm()
    for _ in range(30):
        d.step(buttons=("forward",))
    assert d.u[1] > 0
    assert d.step(buttons=("forward",), **failure) == ZERO
    reason = d.s.fault
    assert reason
    d.teleop = False
    d.wait()
    assert d.step("confirm") == ZERO and d.s.fault == reason and not d.s.armed


def test_restrained_output_below_agreement_limit() -> None:
    d = Desk("shoulder")
    d.arm()
    assert d.step(bad={"duty": .001}) == ZERO
    assert d.s.fault and not d.s.armed


def test_disable_after_return_cuts_holding_voltage() -> None:
    d = Desk()
    d.arm()
    for move, target in (("forward", "endpoint_hold"), ("home", "ready")):
        for n in range(800):
            d.step(buttons=(move,))
            if n and d.s.frame.phase == target:
                break
        d.step()
    assert d.s.frame.valid and d.s.frame.phase == "ready" and d.s.frame.outbound_id == 1
    # Reproduce a holding request above the agreement threshold before DS cuts power.
    d.s._sent = (0., .08)
    d.teleop = False
    d.u = ZERO
    assert d.step() == ZERO
    assert not d.s.fault and not d.s.armed
    assert d.s.frame.valid and d.s.frame.outbound_id == 1


def test_reset_evidence() -> None:
    d = Desk()
    d.arm()
    assert d.step(bad={"reset": True, "sticky_warnings": 1}) == ZERO
    assert d.s.fault and "CAN 9" in d.s.fault


def test_stationary_lead_cannot_mask_moving_motor() -> None:
    d = Desk()
    d.arm()
    d.step(buttons=("forward",), bad={"v": math.radians(.2)})
    assert d.s.controller.phase == "ready"
    d.step(buttons=("forward",))
    assert d.s.controller.phase == "ready"  # still requires a fresh press


def test_impossible_displacement_even_when_all_encoders_agree() -> None:
    d = Desk()
    d.arm()
    d.plant.theta2 += math.radians(1.5)
    assert d.step(buttons=("forward",)) == ZERO
    assert d.s.fault


@pytest.mark.parametrize("joint", ["shoulder", "elbow"])
def test_walk(joint: Joint) -> None:
    d = Desk(joint)
    d.arm()
    for move in ("forward", "home", "reverse", "home"):
        for n in range(800):
            u = d.step(buttons=(move,))
            assert not d.s.fault, d.s.fault
            assert u[int(joint == "shoulder")] == 0.
            if n > 0 and d.s.frame.phase == ("ready" if move == "home" else "endpoint_hold"):
                break
        else:
            pytest.fail("did not reach target")
        d.step()
    assert d.s.frame.valid
    assert d.s.controller.speed == pytest.approx(math.radians(10))


@pytest.mark.parametrize("buttons", [("forward", "reverse"), ("abort",), ()])
def test_stop(buttons: tuple[str, ...]) -> None:
    d = Desk()
    d.arm()
    for _ in range(80):
        d.step(buttons=("forward",))
    d.step(buttons=buttons)
    assert d.s.frame.phase == "braking" and not d.s.frame.valid
    for _ in range(160):
        d.step(buttons=("reverse",))
    assert d.s.frame.phase == ("fault" if buttons else "stopped_hold")
    assert d.s.frame.leg_id == 1


def test_hardware_log(tmp_path: Path) -> None:
    from subsystems.arm_hardware_log import HardwareLog
    from wpiutil.log import DataLogReader

    d = Desk()
    d.arm()
    log = HardwareLog(tmp_path, profile("elbow"))
    assert log.ready.wait(2)
    for _ in range(40):
        d.step(buttons=("forward",))
        assert log.append(d.s.frame, d.s._last, d.s.margin)
    log.finish("interrupted")
    assert log.done.wait(2)
    manifest = json.loads((log.folder / "session.json").read_text())
    assert manifest["fault"] == "interrupted" and manifest["samples"] == 40
    names = {}
    volts = []
    evidence = []
    for r in DataLogReader(str(log.folder / "elbow.wpilog")):
        if r.isStart():
            names[r.getStartData().entry] = r.getStartData().name
        elif not r.isControl() and names[r.getEntry()] == "voltage-elbow-elbow":
            volts.append(r.getDouble())
        elif not r.isControl() and names[r.getEntry()] == "ArmExperiment/hardware":
            evidence.append(json.loads(r.getString()))
    assert volts[-1] == pytest.approx(d.s._last.applied[1])
    assert volts[-1] != d.s.frame.volts[1]
    assert "ArmExperiment/estimated-accel-elbow" in names.values()
    assert len(evidence) == 40
    for m in evidence[-1]["motors"]:
        assert not any(m[k] for k in ("faults", "warnings", "sticky_faults", "sticky_warnings", "reset"))
    assert not log.append(d.s.frame, d.s._last, d.s.margin)


@pytest.mark.parametrize("joint", ["elbow", "shoulder"])
def test_full_hardware_recording(joint: Joint, tmp_path: Path) -> None:
    """Ideal measured trajectories for offline protocol checks; no real arm data."""
    from subsystems.arm_hardware_log import HardwareLog
    from subsystems.arm_profile import Leg

    p = replace(profile(joint), accel=math.radians(20), kv=1., ka=.15, kg=.2)
    d = Desk(joint)
    d.s = HardwareSession({joint: p})
    d.step(joint)
    d.arm()
    log = HardwareLog(Path(os.environ.get("ARM_TEST_EVIDENCE", tmp_path)), p)
    assert log.ready.wait(2)
    i = int(joint == "elbow")
    q = HOME[i]

    def tick(move: str, angle: float, v: float) -> None:
        d.n += 1
        t = d.n*.02
        active = Motor(angle-HOME[i], v, d.u[i]/12, 12., 1.)
        idle = Motor(0., 0., 0., 12., 0.)
        motors = (idle,)*3+(active,)*3 if i else (active,)*3+(idle,)*3
        obs = Observation(t, t-.013, motors)
        d.u = d.s.tick(obs, Controls("teleop", buttons=(move,) if move else ()))
        assert not d.s.fault, d.s.fault
        # Accelerated test time: let the real background writer catch up.
        if log._queue.qsize() >= 32:
            with log._queue.not_full:
                assert log._queue.not_full.wait_for(lambda: len(log._queue.queue) < 32, timeout=2)
        assert log.append(d.s.frame, obs, d.s.margin)

    for speed in (5, 10, 15):
        for move in ("forward", "home", "reverse", "home"):
            sign = {"forward": 1, "reverse": -1, "home": 0}[move]
            end = HOME[i]+sign*math.radians(30 if i else 20)
            leg = Leg(q, end, math.radians(speed), p.accel)
            tick(move, q, 0.)
            for n in range(1, math.ceil((leg.duration+1)/.02)):
                ref = leg.at(n*.02)
                tick(move, ref.q, ref.v)
            q = end
            tick("", q, 0.)
            assert d.s.frame.valid
            assert d.s.frame.phase == ("ready" if move == "home" else "endpoint_hold")
    d.teleop = False
    d.u = ZERO
    assert d.step() == ZERO and not d.s.fault
    log.finish(d.s.fault, d.s._last)
    assert log.done.wait(5) and not log.error
    manifest = json.loads((log.folder / "session.json").read_text())
    assert manifest["samples"] > 1000 and len(manifest["last_status"]) == 6
