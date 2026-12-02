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

        # The arm is limited to its range
        # self._first_stage_pid.enableContinuousInput(-math.pi, math.pi)

        self._first_stage_arm_feedforward = ArmFeedforward(
            ArmConstants.kFirstStageArmS,
            ArmConstants.kFirstStageArmG,
            ArmConstants.kFirstStageArmV,
        )

        self._first_stage_pid.reset(self.getFirstStageAngle())

        # Last commanded values, published for dashboard tuning.
        self._last_pid_output = 0.0
        self._last_ff_output = 0.0
        self._last_voltage = 0.0

        # Mechanism2d: green is where the arm is, red is where the profile
        # wants it to be. Dimensions and the root position are in meters.
        self._mechanism = wpilib.Mechanism2d(1.5, 1.0)
        root = self._mechanism.getRoot("FirstStage", 0.25, 0.25)
        self._arm_ligament = root.appendLigament(
            "Arm",
            ArmConstants.kFirstStageArmLengthMeters,
            math.degrees(self.getFirstStageAngle()),
            8,
            wpilib.Color8Bit(0, 200, 0),
        )
        self._setpoint_ligament = root.appendLigament(
            "Setpoint",
            ArmConstants.kFirstStageArmLengthMeters,
            math.degrees(self.getFirstStageAngle()),
            2,
            wpilib.Color8Bit(255, 80, 80),
        )
        wpilib.SmartDashboard.putData("Arm/Mechanism", self._mechanism)

        
    def setDesiredAngle(self, angle: float):
        '''
        input angle radians
        
        zero when arm is parallel to ground and facing front of the robot
        '''

        pid_output = self._first_stage_pid.calculate(self.getFirstStageAngle(), angle)

        setpoint = self._first_stage_pid.getSetpoint()
        ff_output = self._first_stage_arm_feedforward.calculate(
            setpoint.position, setpoint.velocity
        )

        self._last_pid_output = pid_output
        self._last_ff_output = ff_output
        self._last_voltage = ff_output + pid_output
        self._setVoltage(self._last_voltage)


    def _setVoltage(self, voltage: float):
        '''
        set voltage for all motors powering the first stage of the arm
        '''
        for motor in self._arm_motors:
            motor.setVoltage(voltage)

    def publishTelemetry(self) -> None:
        '''
        publish first stage state and the Mechanism2d for dashboard tuning
        '''
        angle = self.getFirstStageAngle()
        setpoint = self._first_stage_pid.getSetpoint()

        # Green ligament = measured angle, red = profile setpoint.
        self._arm_ligament.setAngle(math.degrees(angle))
        self._setpoint_ligament.setAngle(math.degrees(setpoint.position))

        wpilib.SmartDashboard.putNumber("Arm/Angle (deg)", math.degrees(angle))
        wpilib.SmartDashboard.putNumber(
            "Arm/Setpoint (deg)", math.degrees(setpoint.position)
        )
        wpilib.SmartDashboard.putNumber(
            "Arm/Velocity (rad/s)", self.getFirstStageVelocity()
        )
        wpilib.SmartDashboard.putNumber(
            "Arm/Setpoint Velocity (rad/s)", setpoint.velocity
        )
        wpilib.SmartDashboard.putNumber("Arm/Voltage (V)", self._last_voltage)
        wpilib.SmartDashboard.putNumber(
            "Arm/PID Output (V)", self._last_pid_output
        )
        wpilib.SmartDashboard.putNumber("Arm/FF Output (V)", self._last_ff_output)
        wpilib.SmartDashboard.putBoolean(
            "Arm/At Goal", self._first_stage_pid.atGoal()
        )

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

    def getFirstStageMotors(self) -> list[rev.SparkMax]:
        '''Return the first stage Spark MAX controllers (simulation access).'''
        return self._arm_motors

    def getFirstStagePid(self) -> ProfiledPIDControllerRadians:
        '''Return the first stage profiled position controller.'''
        return self._first_stage_pid