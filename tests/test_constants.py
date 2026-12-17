"""Physical unit and wiring-invariant checks on constants.py.

These are pure-Python and never touch the HAL. Hardware facts (the 4" wheel,
MK4i L2 6.75:1 drive ratio, and 1/60 arm motor gearing) are written as
independent literals so the derived constants cannot merely agree with their
own definitions.
"""

import math

import pytest

from constants import ArmConstants, DriveConstants, ModuleConstants

_FOUR_INCH_WHEEL_METERS = 4.0 * 0.0254
_MK4I_L2_DRIVE_GEAR_RATIO = 6.75
_ARM_MOTOR_TO_JOINT_RATIO = 1.0 / 60.0


def test_drive_encoder_converts_motor_turns_and_rpm_to_wheel_motion() -> None:
    """One motor turn drives one wheel circumference / gear ratio in meters."""
    circumference = math.pi * _FOUR_INCH_WHEEL_METERS
    expected_distance_per_motor_turn = circumference / _MK4I_L2_DRIVE_GEAR_RATIO

    assert DriveConstants.kWheelDiameterMeters == pytest.approx(_FOUR_INCH_WHEEL_METERS)
    assert DriveConstants.kWheelCircumferenceMeters == pytest.approx(circumference)
    assert DriveConstants.kDriveEncoderPositionFactor == pytest.approx(
        expected_distance_per_motor_turn
    )
    # Spark MAX native velocity is RPM: one minute is sixty seconds.
    assert DriveConstants.kDriveEncoderVelocityFactor == pytest.approx(
        expected_distance_per_motor_turn / 60.0
    )


def test_arm_encoder_factors_convert_motor_turns_and_rpm_to_joint_units() -> None:
    """Each stage's 1/60 gearbox scales motor rotations and RPM to joint units."""
    expected_position = 2.0 * math.pi * _ARM_MOTOR_TO_JOINT_RATIO
    expected_velocity = expected_position / 60.0
    for position_factor, velocity_factor in (
        (
            ArmConstants.kFirstStageEncoderPositionFactor,
            ArmConstants.kFirstStageEncoderVelocityFactor,
        ),
        (
            ArmConstants.kSecondStageEncoderPositionFactor,
            ArmConstants.kSecondStageEncoderVelocityFactor,
        ),
    ):
        assert position_factor == pytest.approx(expected_position)
        assert velocity_factor == pytest.approx(expected_velocity)


def test_arm_home_angles_define_shoulder_up_and_elbow_folded_back() -> None:
    """Home is shoulder up (90 deg) with the elbow folded back (180 deg)."""
    assert ArmConstants.kFirstStageHomeAngle == pytest.approx(math.pi / 2.0)
    assert ArmConstants.kSecondStageHomeAngle == pytest.approx(math.pi)


def test_first_stage_travel_stays_clear_of_measured_hard_stops() -> None:
    """Travel limits stay inside the measured stops and keep extend reachable."""
    front_stop = math.radians(20.7)
    back_stop = math.radians(151.0)
    assert ArmConstants.kFirstStageMinAngle > front_stop
    assert ArmConstants.kFirstStageMaxAngle < back_stop
    assert ArmConstants.kFirstStageMinAngle < ArmConstants.kExtendPoseRadians[0]
    assert ArmConstants.kExtendPoseRadians[0] < ArmConstants.kFirstStageMaxAngle


def test_module_locations_are_four_distinct_symmetric_corners() -> None:
    """The four module locations form a rectangle centered on the origin."""
    locations = DriveConstants.kModuleLocations
    assert len(locations) == 4

    half_wheel_base = DriveConstants.kWheelBase / 2.0
    half_track_width = DriveConstants.kTrackWidth / 2.0
    assert sorted(loc.x for loc in locations) == pytest.approx(
        [-half_wheel_base, -half_wheel_base, half_wheel_base, half_wheel_base]
    )
    assert sorted(loc.y for loc in locations) == pytest.approx(
        [-half_track_width, -half_track_width, half_track_width, half_track_width]
    )
    assert len({(loc.x, loc.y) for loc in locations}) == 4


def test_can_id_tables_have_four_unique_ids() -> None:
    """Each module needs one drive, one turn, and one CANcoder ID."""
    id_tables = (
        ModuleConstants.kDriveMotorCanIds,
        ModuleConstants.kTurnMotorCanIds,
        ModuleConstants.kTurnCanCoderIds,
    )
    for ids in id_tables:
        assert len(ids) == 4
        assert len(set(ids)) == 4

    all_ids = [can_id for ids in id_tables for can_id in ids]
    assert len(set(all_ids)) == 12


def test_angular_offsets_match_module_count() -> None:
    """There is exactly one calibration offset per module."""
    assert len(ModuleConstants.kAngularOffsets) == 4


def test_speed_limits_are_positive() -> None:
    """Kinematics and motion-profile limits must be usable by WPILib."""
    assert DriveConstants.kMaxSpeedMetersPerSecond > 0.0
    assert DriveConstants.kMaxAngularSpeed > 0.0
    assert DriveConstants.kModuleMaxAngularAcceleration > 0.0
