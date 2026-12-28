"""Pure-Python unit and wiring checks on constants.py using independent literals."""

import math

import pytest

from constants import ArmConstants, DriveConstants, ModuleConstants

def test_can_id_uniqueness() -> None:
    """CAN ids must be unique"""
    id_tables = (
        ModuleConstants.kDriveMotorCanIds,
        ModuleConstants.kTurnMotorCanIds,
        ModuleConstants.kTurnCanCoderIds,
        ArmConstants.kFirstStageMotorIDs,
        ArmConstants.kSecondStageMotorIDs,
    )

    # Check uniqueness inside each table
    for ids in id_tables:
        assert len(set(ids)) == len(ids)

    # Overall uniqueness
    all_ids = [can_id for ids in id_tables for can_id in ids]
    assert len(set(all_ids)) == len(all_ids)


def test_preset_arm_poses_inside_travel_limits() -> None:
    '''All angles in radians.'''
    def inside_travel_limits(angle1, angle2) -> bool:
        return (
            angle1 >= ArmConstants.kFirstStageMinAngle and 
            angle1 <= ArmConstants.kFirstStageMaxAngle and
            angle2 >= ArmConstants.kSecondStageMinAngle and
            angle2 <= ArmConstants.kSecondStageMaxAngle
        )
    
    assert inside_travel_limits(ArmConstants.kFirstStageHomeAngle, ArmConstants.kSecondStageHomeAngle)
    assert inside_travel_limits(*ArmConstants.kExtendPoseRadians)
    assert inside_travel_limits(*ArmConstants.kStowPoseRadians)
