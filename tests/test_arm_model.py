"""Pure-Python checks on the two-link arm model in physics.py.

These exercise the coupled rigid-body model directly: no HAL, no robot
fixture. They pin the signs, the gravity coupling and the travel limits that
the simulator relies on.
"""

import math

import pytest

from constants import ArmConstants
from physics import _ArmSim


def test_shoulder_falls_under_gravity_with_no_voltage() -> None:
    """Gravity pulls an unpowered arm down to hang straight below its pivot."""
    sim = _ArmSim(theta1=0.5, theta2=0.0)

    for _ in range(1000):
        sim.update(0.0, 0.0, 0.02)

    assert sim.theta1 == pytest.approx(-math.pi / 2.0, abs=0.05)
    assert sim.omega1 == pytest.approx(0.0, abs=0.01)


def test_holding_voltage_holds_the_pose() -> None:
    """The torque feedforward that balances gravity keeps the arm still."""
    sim = _ArmSim(theta1=0.4, theta2=0.0)
    gravity1, gravity2 = sim._gravity_torque()
    first_voltage = gravity1 / sim._first_torque_per_volt
    second_voltage = gravity2 / sim._second_torque_per_volt

    for _ in range(100):
        sim.update(first_voltage, second_voltage, 0.02)

    assert sim.theta1 == pytest.approx(0.4, abs=1e-6)
    assert sim.theta2 == pytest.approx(0.0, abs=1e-6)


def test_positive_shoulder_voltage_raises_the_arm() -> None:
    """A positive voltage must produce a positive shoulder angle change."""
    sim = _ArmSim(theta1=0.1, theta2=0.0)

    sim.update(6.0, 0.0, 0.02)

    assert sim.theta1 > 0.1


def test_shoulder_gravity_depends_on_the_elbow_angle() -> None:
    """This is the coupling the one-link feedforward cannot represent."""
    straight = _ArmSim(theta1=0.0, theta2=0.0)
    folded_up = _ArmSim(theta1=0.0, theta2=math.pi / 2.0)

    straight_gravity, straight_elbow = straight._gravity_torque()
    folded_gravity, folded_elbow = folded_up._gravity_torque()

    # With the upper link vertical its cos term is zero, so the shoulder only
    # carries the first link's weight at half its length plus the second
    # link's mass acting at the elbow pivot.
    assert folded_gravity == pytest.approx(
        9.81
        * (
            ArmConstants.kFirstStageArmMassKg
            * ArmConstants.kFirstStageArmCenterOfMassMeters
            + ArmConstants.kSecondStageArmMassKg
            * ArmConstants.kFirstStageArmLengthMeters
        )
    )
    assert folded_elbow == pytest.approx(0.0, abs=1e-9)
    assert folded_gravity < straight_gravity
    assert folded_elbow < straight_elbow


def test_elbow_gravity_uses_the_absolute_link_angle() -> None:
    """theta1 + theta2 = pi/2 means the upper link is vertical."""
    sim = _ArmSim(theta1=math.pi / 4.0, theta2=math.pi / 4.0)
    _, elbow_gravity = sim._gravity_torque()

    assert elbow_gravity == pytest.approx(0.0, abs=1e-9)


def test_shoulder_inertia_grows_when_the_elbow_folds_out() -> None:
    """M11 gains 2*m2*L1*c2*cos(theta2), so the folded and straight poses differ."""
    straight = _ArmSim(theta2=0.0)
    folded = _ArmSim(theta2=math.pi / 2.0)

    straight_m11, _, _ = straight._mass_matrix()
    folded_m11, _, _ = folded._mass_matrix()

    expected_swing = (
        2.0
        * ArmConstants.kSecondStageArmMassKg
        * ArmConstants.kFirstStageArmLengthMeters
        * ArmConstants.kSecondStageArmCenterOfMassMeters
    )
    assert straight_m11 - folded_m11 == pytest.approx(expected_swing)


def test_second_stage_encoder_reports_absolute_link_angle() -> None:
    """The mounted second-stage encoder measures link 2 relative to the base."""
    sim = _ArmSim(theta1=0.5, theta2=0.3)
    sim.omega1 = 1.2
    sim.omega2 = 0.8

    encoder_angle = (
        sim.second_stage_encoder_rotations
        * ArmConstants.kAbsEncoderPosistionConversionFactor2
    )
    encoder_velocity = (
        sim.second_stage_encoder_rotations_per_second
        * ArmConstants.kAbsEncoderVelocityConversionFactor2
    )

    assert encoder_angle == pytest.approx(sim.theta1 + sim.theta2)
    assert encoder_velocity == pytest.approx(sim.omega1 + sim.omega2)


def test_joints_stay_inside_their_travel_limits() -> None:
    """Full voltage for five seconds must not escape the hard stops."""
    sim = _ArmSim(theta1=0.0, theta2=0.0)

    for _ in range(250):
        sim.update(12.0, 12.0, 0.02)

    assert ArmConstants.kFirstStageMinAngle <= sim.theta1
    assert sim.theta1 <= ArmConstants.kFirstStageMaxAngle
    assert ArmConstants.kSecondStageMinAngle <= sim.theta2
    assert sim.theta2 <= ArmConstants.kSecondStageMaxAngle
    assert math.isfinite(sim.omega1)
    assert math.isfinite(sim.omega2)
