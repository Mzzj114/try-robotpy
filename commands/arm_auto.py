from pathplannerlib.auto import AutoBuilder, PathPlannerAuto, NamedCommands
from constants import AutoConstants

from subsystems.arm import Arm
from subsystems.swerve_drive import SwerveDrive
from commands.align_to_pose import AlignToPose

def getArmAuto(arm: Arm, swerve: SwerveDrive) -> PathPlannerAuto:
    # Named commands for the PathPlanner autos. PathPlanner resolves these
    # while it parses the .auto file, which happens inside PathPlannerAuto's
    # constructor, so they must be registered before the auto is loaded.
    # An unregistered name is only a warning, so the auto silently skips it.
    NamedCommands.registerCommand("ExtendArm", arm.extendArm())
    NamedCommands.registerCommand("RetractArm", arm.retractArm())
    NamedCommands.registerCommand("Grab", arm.grabGamePiece())
    NamedCommands.registerCommand("Release", arm.releaseGamePiece())
    NamedCommands.registerCommand(
        "Align", AlignToPose(swerve, AutoConstants.kArmAlignPose)
    )

    return PathPlannerAuto(AutoConstants.kAutoName)