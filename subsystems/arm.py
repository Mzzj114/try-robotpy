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
        self._arm_motors: list[rev.SparkMax] = [] 

        for canID in ArmConstants.kFirstStageMotorIDs:
            self._arm_motors.append(rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless))
        
            #configuration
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
            self._arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters,)


        self._absolute_encoder = self._arm_motors[0].getAbsoluteEncoder()

        # Controllers
        
        self._first_stage_pid = ProfiledPIDControllerRadians(
            ArmConstants.kFirstStageArmP,
            ArmConstants.kFirstStageArmI,
            ArmConstants.kFirstStageArmD,
            TrapezoidProfileRadians.Constraints(
                ArmConstants.kMaxAngularSpeed,
                ArmConstants.kModuleMaxAngularAcceleration,
            )
        )
        
        self._first_stage_pid.enableContinuousInput(-math.pi, math.pi)

        self._first_stage_arm_feedforward = ArmFeedforward(
            ArmConstants.kFirstStageArmS,
            ArmConstants.kFirstStageArmG,
            ArmConstants.kFirstStageArmV,
        )

        
    def setDesiredAngle(self, angle: float):
        '''
        input angle radians
        
        zero when arm is parallel to ground and facing front of the robot
        '''

        ff_output = self._first_stage_arm_feedforward.calculate(self.getFirstStageAngle(), self.getFirstStageVelocity())

        pid_output = self._first_stage_pid.calculate(self.getFirstStageAngle(), angle)
        
        output_voltage = ff_output + pid_output

        self._setVoltage(output_voltage)


    def _setVoltage(self, voltage: float):
        '''
        set voltage for all motors powering the first stage of the arm
        '''
        for motor in self._arm_motors:
            motor.setVoltage(voltage)

    def getFirstStageAngle(self):
        '''
        return in radians
        '''
        return self._absolute_encoder.getPosition() * ArmConstants.kAbsEncoderPosistionConversionFactor

    def getFirstStageVelocity(self):
            '''
            return in radians/s
            '''
            return self._absolute_encoder.getVelocity() * ArmConstants.kAbsEncoderVelocityConversionFactor