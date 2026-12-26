#!/usr/bin/env python3
"""RobotPy Command-based robot with an MK4i NEO Vortex swerve drivetrain."""

import os
from pathlib import Path

import commands2
import wpilib
from commands2.button import CommandXboxController, Trigger
from commands2.sysid import SysIdRoutine
from pathplannerlib.auto import AutoBuilder

from commands.module_test import ModuleTestCommand
from commands.swerve_drive import SwerveDriveCommand
from commands.align_to_pose import AlignToPose
from commands.sysid import SteeringSysIdCommands
from commands.tune_path_pid import TunePathRotationPID, TunePathTranslationPID
from commands.tune_pid import TuneDrivePID, TuneTurnFF, TuneTurnPID
from constants import ArmConstants, AutoConstants, OIConstants

from debug_agent import DebugAgent
from subsystems.swerve_drive import SwerveDrive
from subsystems.arm import Arm
from subsystems.arm_profile import Qualification
from commands.arm_auto import getArmAuto


class Robot(commands2.TimedCommandRobot):
    def robotInit(self) -> None:
        """Create subsystems, input devices, and default commands."""

        self.hardware_sysid = ArmConstants.kHardwareSysId
        if self.hardware_sysid:
            # Dedicated startup: never register drive, ordinary commands, tuning or debug.
            self._capture = False
            self.arm = Arm(hardware=True)
            self.addPeriodic(self.arm.hardware.publish, .1)
            return

        self.swerve = SwerveDrive()

        self._capture = wpilib.RobotBase.isSimulation() and os.getenv("ARM_EXPERIMENT_SIM") == "1"
        self.arm = Arm(capture=self._capture)

        # Run dashboard telemetry at 10/1 Hz instead of every 20 ms loop.
        # Odometry and control still run at the full loop rate.
        self.addPeriodic(self.swerve.publishTelemetry, 0.1)
        self.addPeriodic(self.swerve.publishSlowTelemetry, 1.0, 0.05)
        self.addPeriodic(self.arm.updateDashboardTuning, 0.1)
        self.addPeriodic(self.arm.publishTelemetry, 0.1)

        if self._capture:
            self.swerve.stop()
            return

        self.driver_controller = CommandXboxController(
            OIConstants.kDriverControllerPort
        )


        # Preload auto at startup so autonomousInit does not parse JSON on the field.
        self.auto_command = getArmAuto(self.arm, self.swerve)

        # SysId (uncomment both lines before characterizing steering)
        # self.startDataloger()
        # self.configureSysidKeybinds()
        self.steering_sysid = SteeringSysIdCommands(self.swerve)

        self.configureKeybinds()

        # Live swerve tuning commands; each interrupts default teleop drive.
        wpilib.SmartDashboard.putData(
            "Tune/Tune Drive PID", TuneDrivePID(self.swerve)
        )
        wpilib.SmartDashboard.putData(
            "Tune/Tune Turn PID", TuneTurnPID(self.swerve)
        )
        wpilib.SmartDashboard.putData(
            "Tune/Tune Turn FF", TuneTurnFF(self.swerve)
        )

        wpilib.SmartDashboard.putData(
            "Tune/Tune Path Translation PID",
            TunePathTranslationPID(self.swerve),
        )

        wpilib.SmartDashboard.putData(
            "Tune/Tune Path Rotation PID",
            TunePathRotationPID(self.swerve),
        )

        wpilib.SmartDashboard.putData(
            "Test/Module State", ModuleTestCommand(self.swerve)
        )

        # Test-only NetworkTables Python REPL
        self.debug = DebugAgent(self)

    def selectArmExperiment(self, qualification: Qualification, path: Path) -> bool:
        """Local harness only. Recheck the signed plant trials before opening a log."""
        if not self._capture or not wpilib.RobotBase.isSimulation() or wpilib.DriverStation.isEnabled():
            return False
        return self.arm._selectExperiment(qualification, path)

    def exitArmExperiment(self) -> bool:
        if not self._capture or not wpilib.RobotBase.isSimulation() or wpilib.DriverStation.isEnabled():
            return False
        return self.arm._exitExperiment()

    def configureKeybinds(self) -> None:

        # Default command: field-oriented swerve drive from the driver's Xbox controller.
        # Left stick drives translation; right stick X rotates the chassis.
        self.swerve.setDefaultCommand(
            SwerveDriveCommand(
                self.swerve,
                x_supplier=lambda: -self.driver_controller.getLeftY(),
                y_supplier=lambda: -self.driver_controller.getLeftX(),
                rot_supplier=lambda: -self.driver_controller.getRightX(),
                field_relative=True,
            )
        )

        # self.driver_controller.a().onTrue(TunePathTranslationPID(self.swerve).withTimeout(5))
        # self.driver_controller.b().onTrue(TunePathRotationPID(self.swerve).withTimeout(5))

        # X: pathfind on the fly to the blue-alliance origin, rotating to 0 deg.
        self.driver_controller.x().onTrue(
            AutoBuilder.pathfindToPose(
                AutoConstants.kDriveToOriginPose,
                AutoConstants.kPathfindingConstraints,
            ).andThen(AlignToPose(self.swerve, AutoConstants.kDriveToOriginPose))
        )
        self.driver_controller.y().whileTrue(AlignToPose(self.swerve, AutoConstants.kDriveToOriginPose))

        # Extend on press, retract on release; Arm.periodic() runs the control loop.
        self.driver_controller.a().onTrue(self.arm.extendArm())
        self.driver_controller.a().onFalse(self.arm.retractArm())

    def configureSysidKeybinds(self) -> None:
        # Hold-to-run steering SysId bindings. Put the robot on blocks first;
        # azimuth modules have no hard stop.

        def _button_trigger(button: Trigger) -> Trigger:
            """Ignore button reads when no controller is plugged in."""
            connected = Trigger(
                lambda: self.driver_controller.getHID().isConnected()
            )
            return connected.and_(button)

        _button_trigger(self.driver_controller.a()).whileTrue(
            self.steering_sysid.quasistatic(
                SysIdRoutine.Direction.kForward
            )
        )
        _button_trigger(self.driver_controller.b()).whileTrue(
            self.steering_sysid.quasistatic(
                SysIdRoutine.Direction.kReverse
            )
        )
        _button_trigger(self.driver_controller.x()).whileTrue(
            self.steering_sysid.dynamic(SysIdRoutine.Direction.kForward)
        )
        _button_trigger(self.driver_controller.y()).whileTrue(
            self.steering_sysid.dynamic(SysIdRoutine.Direction.kReverse)
        )

    def startDataloger(self):
        # SysId logs through DataLogManager, so start it before running tests.
        wpilib.DataLogManager.start()
        wpilib.DriverStation.startDataLog(
            wpilib.DataLogManager.getLog()
        )

    def robotPeriodic(self) -> None:
        """Run the command scheduler and publish driver input every loop."""
        if self.hardware_sysid:
            return  # TimedCommandRobot owns the single scheduler tick.
        if self._capture:
            # TimedCommandRobot already runs the scheduler at a 5 ms offset.
            self.swerve.stop()
            return
        commands2.CommandScheduler.getInstance().run()

        # Raw controller axes; confirms the sticks are read and centered.
        wpilib.SmartDashboard.putNumber(
            "Driver/Left X", self.driver_controller.getLeftX()
        )
        wpilib.SmartDashboard.putNumber(
            "Driver/Left Y", self.driver_controller.getLeftY()
        )
        wpilib.SmartDashboard.putNumber(
            "Driver/Right X", self.driver_controller.getRightX()
        )
        wpilib.SmartDashboard.putNumber(
            "Driver/Right Y", self.driver_controller.getRightY()
        )
        wpilib.SmartDashboard.putBoolean(
            "Driver/A Button",
            self.driver_controller.isConnected()
            and self.driver_controller.getHID().getAButton(),
        )
        
        wpilib.SmartDashboard.putNumber(
            "Swerve/Navx Angle", self.swerve.getRotation2d().degrees()
        )
        
        self.debug.periodic()


    def disabledInit(self) -> None:
        if self.hardware_sysid:
            self.arm.hardware.requests.boundary(wpilib.Timer.getFPGATimestamp())
        print("[disabledInit]")

    def disabledPeriodic(self) -> None:
        pass

    def autonomousInit(self) -> None:
        if self.hardware_sysid:
            self.arm.hardware.requests.boundary(wpilib.Timer.getFPGATimestamp())
        if self._capture or self.hardware_sysid:
            return
        print(f"[autonomousInit] Running auto '{AutoConstants.kAutoName}'")
        self.auto_command.schedule()

    def autonomousPeriodic(self) -> None:
        pass

    def teleopInit(self) -> None:
        if self.hardware_sysid:
            self.arm.hardware.requests.boundary(wpilib.Timer.getFPGATimestamp())
        if self._capture or self.hardware_sysid:
            return
        print("[teleopInit]")
        # Do not let a long auto keep driving into the teleop period.
        self.auto_command.cancel()

    def teleopPeriodic(self) -> None:
        pass

    def testInit(self) -> None:
        if self.hardware_sysid:
            self.arm.hardware.requests.boundary(wpilib.Timer.getFPGATimestamp())
        print("[testInit]")

    def testPeriodic(self) -> None:
        pass
