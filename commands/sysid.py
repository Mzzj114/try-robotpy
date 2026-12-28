"""Steering (azimuth) SysId commands.

Runs all four steering motors open-loop while holding drive at 0 V, logging
voltage, angle (rot), and velocity (rot/s) for each module. Start
DataLogManager in robotInit before running, and put the robot on blocks first
since azimuth modules have no hard stop.

Teleop bindings when enabled: A/B quasistatic fwd/rev, X/Y dynamic fwd/rev.

References:
- https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/creating-routine.html
- https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/loading-data.html
- https://docs.wpilib.org/en/stable/docs/software/advanced-controls/system-identification/running-routine.html
"""

import commands2
from commands2.sysid import SysIdRoutine

from constants import SteeringSysIdConstants
from subsystems.swerve_drive import SwerveDrive


class SteeringSysIdCommands:
    """Builds the four steering (azimuth) characterization commands."""

    def __init__(self, swerve: SwerveDrive) -> None:
        """Construct the SysId routine for the steering motors.

        :param swerve: The swerve drivetrain subsystem to characterize.
        """
        self._swerve = swerve
        self._routine = SysIdRoutine(
            SysIdRoutine.Config(
                rampRate=SteeringSysIdConstants.kRampRate,
                stepVoltage=SteeringSysIdConstants.kStepVoltage,
                timeout=SteeringSysIdConstants.kTimeout,
            ),
            SysIdRoutine.Mechanism(
                self._swerve.setSteeringVoltageForSysId,
                self._swerve.logSteeringSysId,
                self._swerve,
                SteeringSysIdConstants.kMechanismName,
            ),
        )

    def _prepare(self) -> commands2.Command:
        """Hold 0 V until all modules stop moving. Release the button to abort."""
        return commands2.RunCommand(
            self._swerve.stopForSteeringSysId, self._swerve
        ).until(self._swerve.isSteeringSysIdReady)

    def quasistatic(self, direction: SysIdRoutine.Direction) -> commands2.Command:
        """Return a quasistatic forward or reverse steering test command."""
        return self._prepare().andThen(
            self._routine.quasistatic(direction).withTimeout(
                SteeringSysIdConstants.kQuasistaticDuration
            )
        )

    def dynamic(self, direction: SysIdRoutine.Direction) -> commands2.Command:
        """Return a dynamic forward or reverse steering test command."""
        return self._prepare().andThen(
            self._routine.dynamic(direction).withTimeout(
                SteeringSysIdConstants.kDynamicDuration
            )
        )
