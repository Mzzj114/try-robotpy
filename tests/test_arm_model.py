"""Pure-Python contract checks on the two-link arm model in physics.py.

These exercise the coupled rigid-body model directly: no HAL, no robot
fixture. Expected holding voltages and inertia effects are derived from the
independent physical constants and equations in docs/arm-control.md rather
than from the model's private helpers.
"""

import math

import pytest
from wpimath.system.plant import DCMotor

from constants import ArmConstants
from physics import _ArmSim

_GRAVITY = 9.81
_FIRST_ENCODER_RADIANS_PER_TURN = 2.0 * math.pi / 4.0
_SECOND_ENCODER_RADIANS_PER_TURN = 2.0 * math.pi / 10.0


def _reference_mass_matrix(theta2: float) -> tuple[float, float, float]:
    """Independent two-link mass matrix (M11, M12, M22) about the shoulder."""
    m1 = ArmConstants.kFirstStageArmMassKg
    m2 = ArmConstants.kSecondStageArmMassKg
    l1 = ArmConstants.kFirstStageArmLengthMeters
    c1 = ArmConstants.kFirstStageArmCenterOfMassMeters
    c2 = ArmConstants.kSecondStageArmCenterOfMassMeters
    i1 = ArmConstants.kFirstStageArmInertiaKgMetersSquared
    i2 = ArmConstants.kSecondStageArmInertiaKgMetersSquared

    cos2 = math.cos(theta2)
    m11 = i1 + i2 + m1 * c1**2 + m2 * (l1**2 + c2**2 + 2 * l1 * c2 * cos2)
    m12 = i2 + m2 * (c2**2 + l1 * c2 * cos2)
    m22 = i2 + m2 * c2**2
    return m11, m12, m22


def _reference_gravity_torques(
    theta1: float, theta2: float
) -> tuple[float, float]:
    """Independent gravity holding torques for the two links."""
    m1 = ArmConstants.kFirstStageArmMassKg
    m2 = ArmConstants.kSecondStageArmMassKg
    l1 = ArmConstants.kFirstStageArmLengthMeters
    c1 = ArmConstants.kFirstStageArmCenterOfMassMeters
    c2 = ArmConstants.kSecondStageArmCenterOfMassMeters
    absolute_angle = theta1 + theta2

    torque1 = _GRAVITY * (
        (m1 * c1 + m2 * l1) * math.cos(theta1)
        + m2 * c2 * math.cos(absolute_angle)
    )
    torque2 = _GRAVITY * m2 * c2 * math.cos(absolute_angle)
    return torque1, torque2


def _torque_per_volt(
    motor_ids: list[int], gear_ratio: float, efficiency: float
) -> float:
    motor = DCMotor.neoVortex(len(motor_ids))
    return (1.0 / gear_ratio) * efficiency * motor.Kt / motor.R


def _reference_holding_voltages(
    theta1: float, theta2: float
) -> tuple[float, float]:
    """Independent joint voltages that balance gravity at a pose."""
    torque1, torque2 = _reference_gravity_torques(theta1, theta2)
    first_torque_per_volt = _torque_per_volt(
        ArmConstants.kFirstStageMotorIDs,
        ArmConstants.kFirstStageGearRatio,
        ArmConstants.kFirstStageArmEfficiency,
    )
    second_torque_per_volt = _torque_per_volt(
        ArmConstants.kSecondStageMotorIDs,
        ArmConstants.kSecondStageGearRatio,
        ArmConstants.kSecondStageArmEfficiency,
    )
    return (
        torque1 / first_torque_per_volt,
        torque2 / second_torque_per_volt,
    )


def _step(
    sim: _ArmSim,
    first_voltage: float,
    second_voltage: float,
    seconds: float,
    dt: float = 0.02,
) -> None:
    for _ in range(round(seconds / dt)):
        sim.update(first_voltage, second_voltage, dt)


def test_shoulder_falls_under_gravity_with_no_voltage() -> None:
    """Gravity pulls an unpowered arm down to hang straight below its pivot."""
    sim = _ArmSim(theta1=0.5, theta2=0.0)

    _step(sim, 0.0, 0.0, 20.0)

    assert sim.theta1 == pytest.approx(-math.pi / 2.0, abs=0.05)
    assert sim.omega1 == pytest.approx(0.0, abs=0.01)


@pytest.mark.parametrize(
    ("theta1", "theta2"),
    [
        (0.4, 0.0),
        (0.0, 0.0),
        (0.0, math.pi / 2.0),
        (math.pi / 4.0, math.pi / 4.0),
        (0.3, -0.2),
    ],
)
def test_independent_holding_voltage_keeps_pose_still(
    theta1: float, theta2: float
) -> None:
    """Voltages from the physical reference balance gravity at each pose."""
    first_voltage, second_voltage = _reference_holding_voltages(theta1, theta2)
    sim = _ArmSim(theta1=theta1, theta2=theta2)

    _step(sim, first_voltage, second_voltage, 2.0)

    assert sim.theta1 == pytest.approx(theta1, abs=1e-5)
    assert sim.theta2 == pytest.approx(theta2, abs=1e-5)
    assert sim.omega1 == pytest.approx(0.0, abs=1e-5)
    assert sim.omega2 == pytest.approx(0.0, abs=1e-5)


def test_positive_shoulder_voltage_raises_the_arm() -> None:
    """A positive voltage must produce a positive shoulder angle change."""
    sim = _ArmSim(theta1=0.1, theta2=0.0)

    sim.update(6.0, 0.0, 0.02)

    assert sim.theta1 > 0.1


def test_folding_the_elbow_changes_the_shoulder_gravity_demand() -> None:
    """Holding voltage for one elbow pose does not hold the other."""
    straight_first, _ = _reference_holding_voltages(0.0, 0.0)
    folded_sim = _ArmSim(theta1=0.0, theta2=math.pi / 2.0)
    folded_sim.update(straight_first, 0.0, 0.02)
    assert folded_sim.theta1 > 0.0
    assert folded_sim.omega1 > 0.0

    folded_first, _ = _reference_holding_voltages(0.0, math.pi / 2.0)
    straight_sim = _ArmSim(theta1=0.0, theta2=0.0)
    straight_sim.update(folded_first, 0.0, 0.02)
    assert straight_sim.theta1 < 0.0
    assert straight_sim.omega1 < 0.0


@pytest.mark.parametrize("theta2", [0.0, math.pi / 2.0])
def test_coupled_inertia_matches_two_link_reference(theta2: float) -> None:
    """Pure shoulder acceleration requires the reference shoulder/elbow torque."""
    theta1 = 0.0
    alpha = 0.2
    m11, m12, _ = _reference_mass_matrix(theta2)
    gravity1, gravity2 = _reference_gravity_torques(theta1, theta2)

    first_torque_per_volt = _torque_per_volt(
        ArmConstants.kFirstStageMotorIDs,
        ArmConstants.kFirstStageGearRatio,
        ArmConstants.kFirstStageArmEfficiency,
    )
    second_torque_per_volt = _torque_per_volt(
        ArmConstants.kSecondStageMotorIDs,
        ArmConstants.kSecondStageGearRatio,
        ArmConstants.kSecondStageArmEfficiency,
    )
    first_voltage = (gravity1 + m11 * alpha) / first_torque_per_volt
    second_voltage = (gravity2 + m12 * alpha) / second_torque_per_volt

    sim = _ArmSim(theta1=theta1, theta2=theta2)
    dt = 0.0001
    sim.update(first_voltage, second_voltage, dt)

    assert sim.omega1 / dt == pytest.approx(alpha, rel=1e-2)
    assert sim.omega2 == pytest.approx(0.0, abs=5e-3)


def test_encoders_report_absolute_second_link_position_in_turns() -> None:
    """Raw Spark MAX turns follow the physical 4:1 and 10:1 encoder gearing."""
    sim = _ArmSim(theta1=0.5, theta2=0.3)

    assert sim.first_stage_encoder_rotations == pytest.approx(
        0.5 / _FIRST_ENCODER_RADIANS_PER_TURN
    )
    assert sim.second_stage_encoder_rotations == pytest.approx(
        (0.5 + 0.3) / _SECOND_ENCODER_RADIANS_PER_TURN
    )


def test_encoder_velocities_are_reported_in_motor_rpm() -> None:
    """The encoder velocity values use the raw motor-shaft RPM unit."""
    sim = _ArmSim(theta1=0.5, theta2=0.3)
    sim.omega1 = 1.2
    sim.omega2 = 0.8

    assert sim.first_stage_encoder_rpm == pytest.approx(
        1.2 * 60.0 / _FIRST_ENCODER_RADIANS_PER_TURN
    )
    assert sim.second_stage_encoder_rpm == pytest.approx(
        (1.2 + 0.8) * 60.0 / _SECOND_ENCODER_RADIANS_PER_TURN
    )


@pytest.mark.parametrize("voltage", [12.0, -12.0])
def test_joints_stay_inside_their_travel_limits(voltage: float) -> None:
    """Full voltage in either direction must not escape the hard stops."""
    sim = _ArmSim(theta1=0.0, theta2=0.0)

    for _ in range(250):
        sim.update(voltage, voltage, 0.02)

    assert ArmConstants.kFirstStageMinAngle <= sim.theta1
    assert sim.theta1 <= ArmConstants.kFirstStageMaxAngle
    assert ArmConstants.kSecondStageMinAngle <= sim.theta2
    assert sim.theta2 <= ArmConstants.kSecondStageMaxAngle
    assert math.isfinite(sim.omega1)
    assert math.isfinite(sim.omega2)
