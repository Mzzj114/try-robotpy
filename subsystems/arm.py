import commands2
import wpilib
from wpimath.controller import PIDController
from wpimath.geometry import Rotation2d

from constants import (
    ModuleConstants,
    DriveConstants,
    ArmConstants,
)
import rev
from wpimath.controller import (
    ProfiledPIDControllerRadians,
    ArmFeedforward,
)
from wpimath.geometry import Rotation2d
from wpimath.trajectory import TrapezoidProfileRadians
import math

from constants import ArmConstants, ArmConstants

class Arm(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()
        self._first_stage_arm_motors: list[rev.SparkMax] = [] 
        self._second_stage_arm_motors: list[rev.SparkMax] = [] 

        for canID in ArmConstants.kFirstStageMotorIDs:
            self._first_stage_arm_motors.append(rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless))
        
            # configuration
            arm_config = rev.SparkMaxConfig()
            arm_config.apply(rev.SparkBaseConfig.Presets.REV_Vortex())
            arm_config.setIdleMode(rev.SparkBaseConfig.IdleMode.kBrake)
            arm_config.smartCurrentLimit(ModuleConstants.kDriveCurrentLimit)
            arm_config.encoder.positionConversionFactor(
                ArmConstants.kMotorPosistionConversionFactor
            )
            arm_config.encoder.velocityConversionFactor(
                ArmConstants.kMotorPosistionConversionFactor
            )
            self._first_stage_arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters
            )

        for canID in ArmConstants.kSecondStageMotorIDs:
            self._second_stage_arm_motors.append(rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless))
        
            # configuration
            arm_config = rev.SparkMaxConfig()
            arm_config.apply(rev.SparkBaseConfig.Presets.REV_Vortex())
            arm_config.setIdleMode(rev.SparkBaseConfig.IdleMode.kBrake)
            arm_config.smartCurrentLimit(ModuleConstants.kDriveCurrentLimit)
            arm_config.encoder.positionConversionFactor(
                ArmConstants.kMotorPosistionConversionFactor
            )
            arm_config.encoder.velocityConversionFactor(
                ArmConstants.kMotorPosistionConversionFactor
            )
            self._second_stage_arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters
            )


        self._first_stage_absolute_encoder = self._first_stage_arm_motors[0].getAbsoluteEncoder()
        self._second_stage_absolute_encoder = self._second_stage_arm_motors[0].getAbsoluteEncoder()

        # TODO: init controls
        # TODO: init visualizer
        
    def setDesiredAngle(self, first_stage_angle: float, second_stage_angle: float) -> None:
        '''
        input angle radians
        
        First stage angle is zero when arm is parallel to ground and facing front of the robot. Positive if it raise.
        Second stage angle is zero when arm is parallel with the first stage arm and is folded. Same positive direction with the measure of first stage angle.
        '''
        pass

    def _setVoltages(self, first_stage_voltage: float, second_stage_voltage):
        '''
        set voltage for motors powering the first and second stage of the arm
        '''
        for motor in self._first_stage_arm_motors:
            motor.setVoltage(first_stage_voltage)

        for motor in self._second_stage_arm_motors:
            motor.setVoltage(second_stage_voltage)

    # TODO: Need to change to support the second stage
    def publishTelemetry(self) -> None:
        '''
        publish first stage state and the Mechanism2d for dashboard tuning
        '''
        pass
        # angle = self.getAngles()
        # setpoint = self._first_stage_pid.getSetpoint()

        # # Green ligament = measured angle, red = profile setpoint.
        # self._arm_ligament.setAngle(math.degrees(angle))
        # self._setpoint_ligament.setAngle(math.degrees(setpoint.position))

        # wpilib.SmartDashboard.putNumber("Arm/Angle (deg)", math.degrees(angle))
        # wpilib.SmartDashboard.putNumber(
        #     "Arm/Setpoint (deg)", math.degrees(setpoint.position)
        # )
        # wpilib.SmartDashboard.putNumber(
        #     "Arm/Velocity (rad/s)", self.getFirstStageVelocity()
        # )
        # wpilib.SmartDashboard.putNumber(
        #     "Arm/Setpoint Velocity (rad/s)", setpoint.velocity
        # )
        # wpilib.SmartDashboard.putNumber("Arm/Voltage (V)", self._last_voltage)
        # wpilib.SmartDashboard.putNumber(
        #     "Arm/PID Output (V)", self._last_pid_output
        # )
        # wpilib.SmartDashboard.putNumber("Arm/FF Output (V)", self._last_ff_output)
        # wpilib.SmartDashboard.putBoolean(
        #     "Arm/At Goal", self._first_stage_pid.atGoal()
        # )

    def getAngles(self) -> tuple[float, float]:
        '''
        return (first stage angle, second stage angle) in radians
        '''
        angle1 = self._first_stage_absolute_encoder.getPosition() * ArmConstants.kAbsEncoderPosistionConversionFactor
        angle2 = self._second_stage_absolute_encoder.getPosition() * ArmConstants.kAbsEncoderPosistionConversionFactor
        return angle1, angle2

    def getVelocities(self) -> tuple[float, float]:
        '''
        return (first stage velocity, second stage velocity) in radians/s
        '''
        omega1 = self._first_stage_absolute_encoder.getVelocity() * ArmConstants.kAbsEncoderVelocityConversionFactor
        omega2 = self._second_stage_absolute_encoder.getVelocity() * ArmConstants.kAbsEncoderVelocityConversionFactor
        return omega1, omega2
