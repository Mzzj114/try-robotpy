from dataclasses import replace
from math import ceil, nan, radians as r
from typing import Literal

import pytest

from constants import Joint, Peaks
from physics import _ArmSim, screen
from subsystems.arm_experiment import Experiment, Frame, Sample
from subsystems.arm_profile import Leg, Qualification

ZERO = (0., 0.)
HOME = (r(90), r(180))
REST = Peaks(ZERO, ZERO, False)
START = Sample(0, 0, HOME, ZERO, REST, True, True, True, True)


class Rig:
    """Synthetic encoder stream; the higher test cap exercises all speed gates."""

    def __init__(self, joint: Joint = "elbow", cap: float = 20) -> None:
        self.exp = Experiment(Qualification(joint, 1., r(cap), ()))
        self.i = int(joint == "elbow")
        self.cap = r(cap)
        self.n = 0
        self.q = HOME[self.i]
        assert not self.exp.press("forward")
        assert self.exp.arm(START)

    def step(self, q: float, v: float, peak: float = 0.) -> Frame:
        self.n += 1
        self.q = q
        t = self.n * .02
        angles = (HOME[0], q) if self.i else (q, HOME[1])
        rates = (0., v) if self.i else (v, 0.)
        p = max(abs(v), peak)
        peaks = Peaks((0., p) if self.i else (p, 0.), ZERO, False)
        frame = self.exp.tick(replace(START, t=t, sensor_t=t, q=angles, v=rates, peaks=peaks))
        assert frame.volts[1 - self.i] == 0
        return frame

    def run(self, move: Literal["forward", "reverse", "home"], mode: str = "") -> Frame:
        assert self.exp.press(move)
        assert not self.exp.press(move)
        direction = {"forward": 1, "reverse": -1, "home": 0}[move]
        goal = HOME[self.i] + direction * r(30 if self.i else 20)
        speed = self.exp.speed
        leg = Leg(self.q, goal, speed, self.cap)
        labels = set()
        for n in range(1, ceil(leg.duration / .02) + 42):
            ref = leg.at(n * .02)
            v, peak = ref.v, 0.
            if mode in ("split", "edge"):
                # Two 60 ms stretches separated by a low sample, or exactly 100 ms.
                inside = n in (90, 91, 92, 93, 95, 96, 97, 98) if mode == "split" else 90 <= n <= 95
                v = min(v, .9 * speed if inside else .9 * speed - r(.01))
                peak = 1.1 * speed
            elif mode == "spike" and n == 90:
                peak = 1.1 * speed + r(.01)
            frame = self.step(ref.q, v, peak)
            assert not self.exp.fault, frame
            assert frame.target_speed == speed
            labels.add(frame.label)
            if n * .02 >= leg.duration + .04:
                assert frame.label == "none"
        assert labels == ({"none", f"quasistatic-{move}"} if direction else {"none"})
        assert not self.exp.press("home")
        self.exp.release()
        return frame


def test_progression() -> None:
    rig = Rig()
    for speed in (5, 10, 15):
        for move in ("forward", "reverse"):
            assert rig.exp.speed == r(speed)
            sweep = rig.run(move, "edge" if move == "forward" else "")
            assert sweep.valid and sweep.phase == "endpoint_hold"
            assert rig.exp.speed == r(speed) and not rig.exp.press("reverse")
            back = rig.run("home")
            assert back.valid and back.outbound_id == sweep.leg_id < back.leg_id
            if move == "forward":
                assert not rig.exp.press("forward")
    assert not rig.exp.press("reverse")


@pytest.mark.parametrize("mode", ["split", "spike"])
@pytest.mark.parametrize("speed", [5, 10, 15])
def test_untested(speed: int, mode: str) -> None:
    rig = Rig()
    while rig.exp.speed < r(speed):
        for move in ("forward", "reverse"):
            rig.run(move)
            rig.run("home")
    frame = rig.run("forward", mode)
    assert not frame.valid and frame.reason == "untested"
    assert not rig.run("home").valid
    assert rig.exp.speed == r(speed) and not rig.exp.press("reverse")


@pytest.mark.parametrize("joint,cap,blocked", [("elbow", 2.5, 10), ("shoulder", 10, 15)])
def test_real_caps(joint: Joint, cap: float, blocked: int) -> None:
    rig = Rig(joint, cap)
    while rig.exp.speed < r(blocked):
        for move in ("forward", "reverse"):
            rig.run(move)
            rig.run("home")
    assert rig.run("forward").reason == "untested"
    rig.run("home")
    assert not rig.exp.press("reverse")


@pytest.mark.parametrize("phase", ["settling", "holding"])
def test_late_outbound_peak(phase: str) -> None:
    rig = Rig()
    assert rig.exp.press("forward")
    leg = Leg(rig.q, r(210), r(5), rig.cap)
    injected = False
    for n in range(1, ceil(leg.duration / .02) + 42):
        ref = leg.at(.02 * n)
        spike = not injected and rig.exp.phase == phase
        frame = rig.step(ref.q, ref.v, r(5.51) if spike else 0.)
        if spike:
            assert frame.phase == phase and frame.label == "none"
            injected = True
    assert injected and frame.phase == "endpoint_hold"
    assert not frame.valid and frame.reason == "untested"
    rig.exp.release()
    assert not rig.run("home").valid
    assert not rig.exp.press("reverse")


@pytest.mark.parametrize("phase", ["endpoint_hold", "stopped_hold"])
@pytest.mark.parametrize("offset,rate", [(.51, 0.), (0., -.26), (0., -.051), (0., .051)])
def test_return_rechecks_hold(phase: str, offset: float, rate: float) -> None:
    rig = Rig()
    frame = rig.run("forward")
    if phase == "stopped_hold":
        assert rig.exp.press("home")
        rig.exp.release()
        for _ in range(20):
            frame = rig.step(rig.q, 0.)
    assert frame.phase == phase
    target = frame.ref.q
    disturbed = rig.step(target + r(offset), r(rate))
    assert disturbed.phase == phase and not rig.exp.fault
    assert not rig.exp.press("home")
    rig.step(target, 0.)
    assert rig.exp.press("home")


def test_interrupted_return() -> None:
    rig = Rig()
    sweep = rig.run("forward")
    assert rig.exp.press("home")
    t = .02 * (rig.n + 1)
    frame = rig.exp.tick(replace(sweep.sample, sensor_t=t, t=t, logging=False))
    assert frame.label == "none" and not frame.valid and frame.outbound_id == sweep.leg_id
    assert rig.exp.fault and rig.exp.speed == r(5) and not rig.exp.press("home")


def test_release_preserves_direction_check() -> None:
    rig = Rig()
    assert rig.exp.press("reverse")
    rig.step(r(180), 0.)
    rig.exp.release()
    frame = rig.step(r(180), r(.51))
    assert frame.reason == rig.exp.fault == "direction"


def test_return_release_loses_credit() -> None:
    rig = Rig()
    sweep = rig.run("forward")
    assert rig.exp.press("home")
    rig.step(r(210), 0.)
    rig.exp.release()
    for _ in range(20):
        frame = rig.step(r(210), 0.)
        assert not frame.valid and frame.outbound_id == sweep.leg_id
    assert not rig.run("home").valid
    rig.run("reverse")
    rig.run("home")
    assert rig.exp.speed == r(5) and rig.exp.press("forward")


def test_logging_fault_brakes_then_holds_until_authority_loss() -> None:
    rig = Rig()
    assert rig.exp.press("forward")
    leg = Leg(rig.q, r(210), r(5), rig.cap)
    for n in range(1, 50):
        ref = leg.at(n * .02)
        rig.step(ref.q, ref.v)
    frame = rig.exp.tick(replace(START, t=1., sensor_t=1., q=(HOME[0], rig.q),
                                 v=(0., r(5)), logging=False))
    assert frame.phase == "braking" and frame.volts[1] > 0
    rig.exp.release()
    rig.n = 50
    for _ in range(50):
        frame = rig.step(frame.ref.q, frame.ref.v)
        assert frame.reason == "logging" and frame.label == "none" and not frame.valid
    assert frame.phase == "fault" and frame.ref.v == 0 and frame.volts[1] != 0
    frame = rig.exp.tick(replace(frame.sample, t=2.02, sensor_t=2.02, authority=False))
    assert frame.phase == "suppressed" and frame.reason == "logging" and frame.volts == ZERO


@pytest.mark.parametrize("joint", ["elbow", "shoulder"])
@pytest.mark.parametrize("sign", [-1, 1])
def test_start_velocity_gate(joint: Joint, sign: int) -> None:
    rig = Rig(joint)
    rate = sign * r(.051)
    rig.step(rig.q, rate)
    assert not rig.exp.press("forward")
    rig.exp.tick(replace(START, t=.04, sensor_t=.04, enabled=False))
    moving = replace(START, t=.06, sensor_t=.06,
                     v=(0., rate) if rig.i else (rate, 0.))
    assert not rig.exp.arm(moving)
    assert rig.exp.arm(replace(START, t=.08, sensor_t=.08))


@pytest.mark.parametrize("joint", ["elbow", "shoulder"])
def test_start_velocity_first_output(joint: Joint) -> None:
    qualification = screen(joint)
    i = int(joint == "elbow")
    for sign in (-1, 1):
        rate = sign * r(.05)
        old_limit = sign * r(.25)
        moving = replace(START, v=(0., old_limit) if i else (old_limit, 0.))
        assert not Experiment(qualification).arm(moving)
        for move in ("forward", "reverse"):
            sim = _ArmSim()
            sim.select_fixture(joint)
            sim.omega1, sim.omega2 = (0., rate) if i else (rate, 0.)
            sample = replace(START, v=(sim.omega1, sim.omega2))
            exp = Experiment(qualification)
            assert exp.arm(sample) and exp.press(move)
            # Apply the first command with the full residual speed still present.
            frame = exp.tick(replace(sample, t=.02, sensor_t=.02))
            assert frame.phase == "outbound" and frame.volts[1 - i] == 0
            sim.update(*frame.volts, .02)
            peaks = sim.take_peaks()
            assert max(peaks.accel) <= r(36)
            assert max(peaks.speed) <= r(20)


@pytest.mark.parametrize("joint", ["elbow", "shoulder"])
def test_measured_release(joint: Joint) -> None:
    qualification = screen(joint)
    assert qualification.accel is not None
    i = int(joint == "elbow")
    leg = Leg(0., r(30 if i else 20), r(5), qualification.accel)
    for sign in (-1, 1):
        for at in (leg.ramp / 2, leg.duration / 2, leg.duration - leg.ramp / 2):
            sim = _ArmSim()
            sim.select_fixture(joint)
            exp = Experiment(qualification)
            assert exp.arm(START) and exp.press("forward" if sign > 0 else "reverse")
            volts = ZERO
            for n in range(1, 700):
                t = n * .02
                sim.update(*volts, .02)
                if t >= at:
                    exp.release()
                sample = replace(START, t=t, sensor_t=t, q=(sim.theta1, sim.theta2),
                                 v=(sim.omega1, sim.omega2), peaks=sim.take_peaks())
                frame = exp.tick(sample)
                volts = frame.volts
                assert not exp.fault and volts[1 - i] == 0
                if t >= at:
                    assert sign * frame.ref.v >= 0 and frame.label == "none"
                    # Small settling corrections must stay inside the opposing-speed trip.
                    assert sign * sample.v[i] >= -r(.5)
                if frame.phase == "stopped_hold":
                    break
            assert frame.phase == "stopped_hold"


@pytest.mark.parametrize("joint", ["shoulder", "elbow"])
@pytest.mark.parametrize("sign", [-1, 1])
@pytest.mark.parametrize("ticks", [10, 50, -10])
def test_release_each_phase(joint: Joint, sign: int, ticks: int) -> None:
    rig = Rig(joint)
    assert rig.exp.press("forward" if sign > 0 else "reverse")
    leg = Leg(rig.q, rig.q + sign * r(30 if rig.i else 20), r(5), rig.cap)
    for n in range(1, ticks if ticks > 0 else ceil(leg.duration / .02) + ticks):
        ref = leg.at(.02 * n)
        frame = rig.step(ref.q, ref.v)
    assert frame.label != "none"
    rig.exp.release()
    assert not rig.exp.press("home")
    for _ in range(80):
        last = frame.ref
        frame = rig.step(last.q, last.v)
        assert not frame.valid and frame.label == "none" and not rig.exp.fault
        assert 0 <= sign * frame.ref.v <= sign * last.v + 1e-12
        assert sign * (frame.ref.q - last.q) >= -1e-12
    assert frame.phase == "stopped_hold" and frame.ref.v == 0
    assert not rig.run("home").valid
    assert rig.exp.press("forward" if sign > 0 else "reverse")


@pytest.mark.parametrize("change,reason", [
    (dict(enabled=False), "disabled"), (dict(authority=False), "authority"),
    (dict(q=(nan, 0)), "nonfinite"), (dict(t=.062), "stale"),
    (dict(t=.15, sensor_t=.15), "stale"),
    (dict(sensor_t=0.), "time"), (dict(locked=False), "fixture"),
    (dict(q=(r(92), r(180))), "drift"), (dict(logging=False), "logging"),
    (dict(v=(0., r(20.01))), "speed"), (dict(v=(r(.7202), 0.)), "acceleration"),
    (dict(peaks=Peaks((r(20.01), 0.), ZERO, False)), "speed"),
    (dict(peaks=Peaks(ZERO, (0., r(36.01)), False)), "acceleration"),
    (dict(peaks=Peaks(ZERO, ZERO, True)), "position"),
    (dict(q=(r(90), r(135.5)), v=(0., -r(.4))), "reserve"),
    (dict(q=(r(90), r(224.5)), v=(0., r(.4))), "reserve"),
    (dict(v=(0., -r(.51))), "direction"), (dict(q=(r(90), r(183))), "tracking"),
])
def test_fault_matrix(change: dict, reason: str) -> None:
    exp = Rig().exp
    assert exp.press("forward")
    frame = exp.tick(replace(replace(START, t=.02, sensor_t=.02), **change))
    assert frame.reason == exp.fault == reason
    assert not frame.valid and frame.label == "none"
    if reason in ("disabled", "authority", "nonfinite", "stale", "time", "reserve"):
        assert frame.volts == ZERO
        assert exp.tick(replace(START, t=.08, sensor_t=.08)).volts == ZERO
    assert not exp.arm(START) and not exp.press("forward")
    exp.tick(replace(START, enabled=False, t=.1, sensor_t=.1))
    assert not exp.press("forward")
    assert exp.arm(replace(START, t=.12, sensor_t=.12))


def test_start_and_saturation() -> None:
    exp = Experiment(Qualification("elbow", 100, r(20), ()))
    for bad in (dict(enabled=False), dict(locked=False), dict(logging=False),
                dict(t=.041), dict(q=(r(90.51), r(180))), dict(v=(0., r(.251)))):
        assert not exp.arm(replace(START, **bad))
    assert not Experiment(Qualification("elbow", 1., None, ())).arm(START)
    assert exp.arm(START) and exp.press("forward")
    frame = exp.tick(replace(START, t=.02, sensor_t=.02, q=(r(90), r(181))))
    assert exp.fault == "saturation" and abs(frame.volts[1]) <= 1.


@pytest.mark.parametrize("reason", ["stall", "timeout"])
def test_stall_and_timeout(reason: str) -> None:
    rig = Rig()
    assert rig.exp.press("forward")
    leg = Leg(rig.q, r(210), r(5), r(20))
    for n in range(1, 450):
        ref = leg.at(n * .02)
        rig.step(ref.q, 0. if reason == "stall" else max(ref.v, r(.26)))
        if rig.exp.fault:
            break
    assert rig.exp.fault == reason
