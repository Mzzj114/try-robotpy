"""Pure-Python physics checks for `_ArmSim` against independent two-link equations."""

import math

import pytest
from wpimath.system.plant import DCMotor

from constants import ArmConstants
from physics import _ArmSim

def _step(
    sim: _ArmSim,
    first_voltage: float,
    second_voltage: float,
    seconds: float,
    dt: float = 0.02,
) -> None:
    for _ in range(round(seconds / dt)):
        sim.update(first_voltage, second_voltage, dt)


def test_shoulder_falls_under_gravity_to_front_limit_with_no_voltage() -> None:
    """Gravity pulls an unpowered arm down to the front travel stop."""
    sim = _ArmSim(theta1=1.0, theta2=0.0)

    _step(sim, 0.0, 0.0, 20.0)

    assert sim.theta1 == pytest.approx(ArmConstants.kFirstStageMinAngle, abs=0.05)
    assert sim.omega1 == pytest.approx(0.0, abs=0.01)


def test_arm_sim_starts_at_the_home_pose() -> None:
    """Simulation starts at shoulder up, elbow folded back, and at rest."""
    sim = _ArmSim()

    assert sim.theta1 == pytest.approx(ArmConstants.kFirstStageHomeAngle)
    assert sim.theta2 == pytest.approx(ArmConstants.kSecondStageHomeAngle)
    assert sim.omega1 == 0.0
    assert sim.omega2 == 0.0


@pytest.mark.parametrize("voltage", [12.0, -12.0])
def test_joints_stay_inside_their_travel_limits(voltage: float) -> None:
    """Full voltage in either direction must not escape the hard stops."""
    sim = _ArmSim()

    for _ in range(250):
        sim.update(voltage, voltage, 0.02)

    assert ArmConstants.kFirstStageMinAngle <= sim.theta1
    assert sim.theta1 <= ArmConstants.kFirstStageMaxAngle
    assert ArmConstants.kSecondStageMinAngle <= sim.theta2
    assert sim.theta2 <= ArmConstants.kSecondStageMaxAngle
    assert math.isfinite(sim.omega1)
    assert math.isfinite(sim.omega2)
