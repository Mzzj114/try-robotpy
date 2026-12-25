"""Isolated simulations of the home-locked arm."""

import math

import pytest

from constants import ArmConstants, Joint
from physics import _ArmSim


def test_hidden_elbow_peak() -> None:
    sim = _ArmSim()
    sim.select_fixture("elbow")
    sim.update(0.0, 0.003, 0.020)
    assert sim.theta1 == math.pi / 2 and sim.omega1 == 0
    assert abs(sim.omega2) / 0.020 < math.radians(36)
    assert sim.take_peaks().accel[1] > math.radians(36)
    assert sim.take_peaks().accel == (0.0, 0.0)


def test_folded_fixture() -> None:
    sim = _ArmSim()
    sim.select_fixture("shoulder")
    sim.update(0.01, 0.0, 0.020)
    assert sim.theta2 == math.pi and sim.omega2 == 0
    assert sim.omega1 != 0


@pytest.mark.parametrize("released", [False, True])
def test_unlocked(released: bool) -> None:
    sim = _ArmSim()
    if released:
        sim.select_fixture("elbow")
        sim.select_fixture(None)
    sim.update(0.0, 0.003, 0.020)
    assert sim.omega1 != 0 and sim.omega2 != 0


# Independent mass, length and time-constant expectations use CAD revision 4fae4f3.
@pytest.mark.parametrize("active, expected_s", [("elbow", 0.002268), ("shoulder", 0.017947)])
def test_locked_row_and_truth(active: Joint, expected_s: float) -> None:
    sim = _ArmSim()
    sim.select_fixture(active)
    m11, _, m22 = sim._mass_matrix()
    gravity1, gravity2 = sim._gravity_torque()
    dt = 0.0005
    sim._step(0.01, -0.01, dt)
    if active == "elbow":
        force = -0.01 * sim._second_torque_per_volt - gravity2
        assert sim.omega2 / dt == pytest.approx(force / m22)
        gravity_volts = 9.81 * 2 * 0.2 / sim._second_torque_per_volt
    else:
        force = 0.01 * sim._first_torque_per_volt - gravity1
        assert sim.omega1 / dt == pytest.approx(force / m11)
        moment = 2.2 * 0.343 + 2 * (0.686 - 0.2)
        gravity_volts = 9.81 * moment / sim._first_torque_per_volt

    # The folded reference must be independent of the current pose.
    kV, kA, kG = _ArmSim(theta2=0.0).truth(active)
    assert kA / kV == pytest.approx(expected_s, rel=0.01)
    assert kG == pytest.approx(gravity_volts)


def test_reject_nonstationary_or_off_home_lock() -> None:
    sim = _ArmSim(theta2=3.0)
    with pytest.raises(ValueError):
        sim.select_fixture("shoulder")
    assert sim.theta2 == 3.0
    sim.omega1 = 0.01
    with pytest.raises(ValueError):
        sim.select_fixture("elbow")
    assert sim.omega1 == 0.01


def test_peak_window_spans_updates() -> None:
    sim = _ArmSim()
    sim.select_fixture("elbow")
    sim.update(0.0, -0.01, 0.020)
    speed = abs(sim.omega2)
    sim.update(0.0, -0.005, 0.020)
    peaks = sim.take_peaks()
    # Gravity starts slowing the elbow just before the first tick ends.
    assert peaks.speed[0] == 0
    assert peaks.speed[1] > speed > abs(sim.omega2)
    inertia = 2.0 * 0.4**2 / 3.0  # Uniform rod about its end (geometry at 4fae4f3).
    assert peaks.accel[1] == pytest.approx(0.01 * sim._second_torque_per_volt / inertia)
    assert not peaks.outside
    assert sim.take_peaks().speed == (0.0, 0.0)


def test_excursion_before_clamp() -> None:
    sim = _ArmSim(theta1=ArmConstants.kFirstStageMaxAngle)
    sim.update(1.0, 0.0, 0.020)
    assert sim.omega1 == 0
    peaks = sim.take_peaks()
    assert peaks.speed[0] > 0 and peaks.outside
    assert not sim.take_peaks().outside


def test_fixture_envelope_inside_mechanical_travel() -> None:
    sim = _ArmSim(theta2=math.radians(135))
    sim.select_fixture("elbow")
    sim.update(0.0, -1.0, 0.020)
    assert sim.take_peaks().outside
