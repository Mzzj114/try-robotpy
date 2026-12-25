import math

import pytest

from constants import Joint
from subsystems.arm_profile import Brake, Leg, Ref, effort, reserve
from physics import _ARM_SUBSTEPS, _ArmSim, screen

r = math.radians


@pytest.mark.parametrize("end", [70, 110])
def test_signed_leg(end: int) -> None:
    leg = Leg(r(90), r(end), r(15), r(20))
    sign = 1 if end > 90 else -1
    samples = [leg.at(i / 1000) for i in range(math.ceil(1000 * leg.duration))]
    assert leg.at(-1) == leg.at(0) == Ref(r(90), 0, 0)
    assert leg.at(leg.duration + 1) == leg.at(leg.duration) == Ref(r(end), 0, 0)
    assert max(abs(p.v) for p in samples) <= r(15) + 1e-10
    assert max(abs(p.a) for p in samples) <= r(20) + 1e-10
    assert leg.at(leg.duration / 2).v == pytest.approx(sign * r(15))
    for a, b in zip(samples, samples[1:]):
        assert sign * (b.q - a.q) >= 0
        assert (b.q - a.q) * 1000 == pytest.approx((a.v + b.v) / 2, abs=1e-7)


def test_short_leg() -> None:
    leg = Leg(0, r(1), r(15), r(20))
    assert 0 < leg.at(leg.duration / 2).v < r(15)
    assert Leg(1, 1, 1, 1).at(1) == Brake(1, 0, 1).at(1) == Ref(1, 0, 0)


def test_delayed_lower_stop() -> None:
    assert reserve(-r(15), .04, r(20)) > reserve(-r(15), 0, r(20)) > r(5.625)
    assert r(65) - reserve(-r(15), .04, r(20)) < r(60)
    assert reserve(-r(15), .04, r(20)) == pytest.approx(
        r(16.44 * .04 + math.pi * 16.44**2 / 80 + 1)
    )
    brake = Brake(r(75), -r(15), r(20))
    assert brake.at(0) == Ref(r(75), -r(15), 0)
    assert brake.at(brake.duration / 2).a == pytest.approx(r(20))
    stop = brake.at(brake.duration)
    assert stop.q == pytest.approx(r(75 - math.pi * 225 / 80))
    assert stop.v == stop.a == 0


@pytest.mark.parametrize("bad", [0, -1, math.nan, math.inf])
def test_invalid_rates(bad: float) -> None:
    with pytest.raises(ValueError):
        Leg(0, 1, bad, 1)
    with pytest.raises(ValueError):
        Brake(0, 1, bad)
    with pytest.raises(ValueError):
        reserve(1, .04, bad)


def test_effort() -> None:
    ref = Ref(.1, -.2, .3)
    assert effort("shoulder", 0, ref, 1) == pytest.approx(
        (.1, -.2 * 1.025 + .0184 * .3 + .369)
    )
    assert effort("elbow", math.pi / 2, ref, 1) == pytest.approx(
        (.1 - math.pi / 2, -.2 * 1.025 + .00232 * .3 - .0855)
    )


@pytest.mark.parametrize("active", ["elbow", "shoulder"])
def test_cadence(active: Joint) -> None:
    assert _ARM_SUBSTEPS == 40
    sim = _ArmSim()
    sim.select_fixture(active)
    elbow = active == "elbow"
    leg = Leg(sim.theta2 if elbow else sim.theta1, r(150 if elbow else 70), r(5), r(20))
    first_violation = None
    for last_tick in range(50):
        q = sim.theta2 if elbow else sim.theta1
        voltage = sum(effort(active, q, leg.at(last_tick * .02), 1))
        sim.update(0 if elbow else voltage, voltage if elbow else 0, .02)
        if max(sim.take_peaks().accel) > r(32):
            first_violation = last_tick
            break
    result = screen(active)
    first = result.trials[0]
    assert first_violation is None or last_tick == first_violation
    if first_violation is not None:
        assert first["failure_s"] == pytest.approx((last_tick + 1) * .02)
        assert first["reason"] == "acceleration"
    if elbow:
        assert first_violation is not None and first["peak_accel"] > r(36)
    assert result.accel == r(2.5 if elbow else 10)
    passed = [t for t in result.trials if t["accel"] == result.accel]
    assert {(t["direction"], t["release"]) for t in passed} == {
        (-1, False), (1, False), (-1, True), (1, True)
    }
    assert all(t["reason"] is None and t["peak_accel"] <= r(32) for t in passed)
    assert all(t["peak_speed"] >= r(4.5) and t["settled"] for t in passed)
    assert all(t["reversed"] == (not t["release"]) for t in passed)
    assert all(t["at_speed_s"] >= .1 for t in passed)
    for cap in (20, 10, 5, 2.5):
        if r(cap) > result.accel:
            assert any(t["accel"] == r(cap) and t["reason"] for t in result.trials)


def test_block_if_no_cap_passes() -> None:
    result = screen("elbow", kp=1000)
    assert result.accel is None
    assert {t["accel"] for t in result.trials if t["reason"]} == {
        r(20), r(10), r(5), r(2.5)
    }
