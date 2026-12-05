"""Pure-Python checks on the two-link gravity feedforward.

These pin the Level 1 gravity model from docs/arm-control.md section 4.3 to
the constants. They never touch the HAL: only the math is exercised.
"""

import math

import pytest

from constants import ArmConstants
from subsystems.arm import gravity_voltages


def test_gravity_at_horizontal_sums_the_shoulder_gains() -> None:
    """Both cos terms are 1 when either link is horizontal and straight."""
    first_stage, second_stage = gravity_voltages(0.0, 0.0)
    assert first_stage == pytest.approx(
        ArmConstants.kFirstStageArmG1 + ArmConstants.kFirstStageArmG2
    )
    assert second_stage == pytest.approx(ArmConstants.kSecondStageArmG)


def test_gravity_vanishes_when_both_links_are_vertical() -> None:
    """Vertical links need no holding torque."""
    first_stage, second_stage = gravity_voltages(math.pi / 2.0, 0.0)
    assert first_stage == pytest.approx(0.0, abs=1e-9)
    assert second_stage == pytest.approx(0.0, abs=1e-9)


def test_folding_the_elbow_drops_the_second_shoulder_term() -> None:
    """At theta1 = 0 and theta2 = pi/2 the upper link is vertical."""
    first_stage, second_stage = gravity_voltages(0.0, math.pi / 2.0)
    assert first_stage == pytest.approx(ArmConstants.kFirstStageArmG1)
    assert second_stage == pytest.approx(0.0, abs=1e-9)


def test_second_stage_gravity_uses_the_absolute_link_angle() -> None:
    """theta1 + theta2 = pi/2 means the upper link is vertical."""
    _, second_stage = gravity_voltages(math.pi / 4.0, math.pi / 4.0)
    assert second_stage == pytest.approx(0.0, abs=1e-9)


def test_gravity_never_exceeds_the_feedforward_gains() -> None:
    """Each voltage is bounded by the sum of the gains that produce it."""
    first_stage_limit = (
        ArmConstants.kFirstStageArmG1 + ArmConstants.kFirstStageArmG2
    )
    second_stage_limit = ArmConstants.kSecondStageArmG

    for first_stage_deg in range(0, 91, 15):
        for second_stage_deg in range(-90, 91, 15):
            first_stage, second_stage = gravity_voltages(
                math.radians(first_stage_deg),
                math.radians(second_stage_deg),
            )
            assert abs(first_stage) <= first_stage_limit + 1e-9
            assert abs(second_stage) <= second_stage_limit + 1e-9
