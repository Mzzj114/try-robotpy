from pathplannerlib.auto import AutoBuilder, PathPlannerAuto, NamedCommands
from constants import AutoConstants

from subsystems.arm import Arm
from subsystems.swerve_drive import SwerveDrive
from commands.align_to_pose import AlignToPose

def getArmAuto(arm: Arm, swerve: SwerveDrive) -> PathPlannerAuto:
    # Register named commands before constructing PathPlannerAuto, which
    # parses the .auto file in __init__ and silently skips unknown names.
    NamedCommands.registerCommand("ExtendArm", arm.extendArm())
    NamedCommands.registerCommand("RetractArm", arm.retractArm())
    NamedCommands.registerCommand("Grab", arm.grabGamePiece())
    NamedCommands.registerCommand("Release", arm.releaseGamePiece())
    NamedCommands.registerCommand(
        "Align", AlignToPose(swerve, AutoConstants.kArmAlignPose)
    )

    return PathPlannerAuto(AutoConstants.kAutoName)