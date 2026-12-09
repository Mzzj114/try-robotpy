"""Two-stage arm (shoulder + elbow) using Level 1 control.

Control structure per joint, from docs/arm-control.md section 4:

    V = kS*sign(qdot) + kV*qdot_setpoint + gravity(q) + PID(q_d - q)

The feedforward predicts the torque the motion needs and the profiled PID
corrects the residual. Each loop runs here on the roboRIO and outputs a
voltage; the Spark MAX onboard controller is not used.

The gravity term is the two-link model, so the shoulder feedforward depends
on the elbow angle and vice versa:

    V1_gravity = kGa*cos(theta1) + kGb*cos(theta1 + theta2)
    V2_gravity = kG *cos(theta1 + theta2)

`wpimath.controller.ArmFeedforward` can only express a single kG*cos(angle)
term, so it is constructed with kG = 0 and the gravity voltage is added here.
"""

import math
from typing import Callable

import commands2
import rev
import wpilib
from wpimath.controller import ArmFeedforward, ProfiledPIDControllerRadians
from wpimath.trajectory import TrapezoidProfileRadians

from constants import ArmConstants, ModuleConstants


def gravity_voltages(
    first_stage_angle: float, second_stage_angle: float
) -> tuple[float, float]:
    """Gravity feedforward voltage for both joints of the two-link arm.

    :param first_stage_angle: theta1 in radians, 0 = horizontal, CCW positive.
    :param second_stage_angle: theta2 in radians relative to link 1, 0 means
        the upper link is collinear with the lower link.
    :return: (first stage, second stage) gravity feedforward voltages, in
        volts. Sign matches a positive voltage raising the link.
    """
    # The upper link's angle in the world frame is theta1 + theta2, which is
    # what both of its gravity terms depend on.
    absolute_angle = first_stage_angle + second_stage_angle

    first_stage = (
        ArmConstants.kFirstStageArmG1 * math.cos(first_stage_angle)
        + ArmConstants.kFirstStageArmG2 * math.cos(absolute_angle)
    )
    second_stage = ArmConstants.kSecondStageArmG * math.cos(absolute_angle)
    return first_stage, second_stage


class Arm(commands2.Subsystem):
    def __init__(self) -> None:
        super().__init__()
        self._first_stage_arm_motors: list[rev.SparkMax] = []
        self._second_stage_arm_motors: list[rev.SparkMax] = []
        self._grabbermotor: rev.SparkMax = rev.SparkMax(ArmConstants.kGrabberCanID, rev.SparkLowLevel.MotorType.kBrushless)

        grabberConfig = rev.SparkBaseConfig()
        grabberConfig.inverted(ArmConstants.kInvertGrabberMotor)

        self._grabbermotor.configure(grabberConfig, 
                                     rev.ResetMode.kResetSafeParameters, rev.PersistMode.kNoPersistParameters,)

        for canID in ArmConstants.kFirstStageMotorIDs:
            self._first_stage_arm_motors.append(
                rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless)
            )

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
                rev.PersistMode.kNoPersistParameters,
            )

        for canID in ArmConstants.kSecondStageMotorIDs:
            self._second_stage_arm_motors.append(
                rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless)
            )

            # configuration
            arm_config = rev.SparkMaxConfig()
            arm_config.apply(rev.SparkBaseConfig.Presets.REV_Vortex())
            arm_config.setIdleMode(rev.SparkBaseConfig.IdleMode.kBrake)
            arm_config.smartCurrentLimit(ModuleConstants.kDriveCurrentLimit)
            arm_config.encoder.positionConversionFactor(
                2.0 * math.pi * ArmConstants.kSecondStageGearRatio
            )
            arm_config.encoder.velocityConversionFactor(
                2.0 * math.pi * ArmConstants.kSecondStageGearRatio
            )
            self._second_stage_arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters,
            )

        self._first_stage_absolute_encoder = (
            self._first_stage_arm_motors[0].getAbsoluteEncoder()
        )
        self._second_stage_absolute_encoder = (
            self._second_stage_arm_motors[0].getAbsoluteEncoder()
        )

        # Controllers. Both joints share the same motion profile limits; give
        # the elbow its own constraints if it turns out slower in practice.
        constraints = TrapezoidProfileRadians.Constraints(
            ArmConstants.kMaxAngularSpeed,
            ArmConstants.kModuleMaxAngularAcceleration,
        )

        self._first_stage_pid = ProfiledPIDControllerRadians(
            ArmConstants.kFirstStageArmP,
            ArmConstants.kFirstStageArmI,
            ArmConstants.kFirstStageArmD,
            constraints,
        )
        self._second_stage_pid = ProfiledPIDControllerRadians(
            ArmConstants.kSecondStageArmP,
            ArmConstants.kSecondStageArmI,
            ArmConstants.kSecondStageArmD,
            constraints,
        )

        # kG is zero: the two-link gravity model above replaces the single
        # kG*cos(angle) term that ArmFeedforward would use. kS and kV stay.
        self._first_stage_feedforward = ArmFeedforward(
            ArmConstants.kFirstStageArmS,
            0.0,
            ArmConstants.kFirstStageArmV,
        )
        self._second_stage_feedforward = ArmFeedforward(
            ArmConstants.kSecondStageArmS,
            0.0,
            ArmConstants.kSecondStageArmV,
        )

        # Start the profiles where the arm actually is, so the first command
        # does not try to run a profile from a stale zero.
        self._first_stage_pid.reset(self.getAngles()[0])
        self._second_stage_pid.reset(self.getAngles()[1])

        # Last commanded values, kept for dashboard tuning.
        self._first_stage_last_pid = 0.0
        self._first_stage_last_ff = 0.0
        self._first_stage_last_voltage = 0.0
        self._second_stage_last_pid = 0.0
        self._second_stage_last_ff = 0.0
        self._second_stage_last_voltage = 0.0

        # Mechanism2d: green is where the arm is, red is where the profiles
        # want it. A child ligament's angle is measured relative to its parent,
        # which is exactly how theta2 is defined, so the drawn angles are the
        # joint angles with no conversion. Dimensions are in meters.
        first_stage_angle, second_stage_angle = self.getAngles()

        self._mechanism = wpilib.Mechanism2d(2.0, 2.0)
        self._mechanism_root = self._mechanism.getRoot("Arm", 0.5, 0.3)

        self._first_stage_ligament = self._mechanism_root.appendLigament(
            "First Stage",
            ArmConstants.kFirstStageArmLengthMeters,
            math.degrees(first_stage_angle),
            8,
            wpilib.Color8Bit(0, 200, 0),
        )
        self._second_stage_ligament = self._first_stage_ligament.appendLigament(
            "Second Stage",
            ArmConstants.kSecondStageArmLengthMeters,
            math.degrees(second_stage_angle),
            8,
            wpilib.Color8Bit(0, 200, 0),
        )

        self._first_stage_setpoint_ligament = self._mechanism_root.appendLigament(
            "First Stage Setpoint",
            ArmConstants.kFirstStageArmLengthMeters,
            math.degrees(first_stage_angle),
            2,
            wpilib.Color8Bit(255, 80, 80),
        )
        self._second_stage_setpoint_ligament = (
            self._first_stage_setpoint_ligament.appendLigament(
                "Second Stage Setpoint",
                ArmConstants.kSecondStageArmLengthMeters,
                math.degrees(second_stage_angle),
                2,
                wpilib.Color8Bit(255, 80, 80),
            )
        )
        wpilib.SmartDashboard.putData("Arm/Mechanism", self._mechanism)


    def setDesiredAngle(
        self, first_stage_angle: float, second_stage_angle: float
    ) -> None:
        """Drive both joints toward the requested angles.

        Call this every loop (e.g. from a RepeatCommand); the profile and the
        controllers advance once per call.

        :param first_stage_angle: desired theta1 in radians. Zero is the arm
            horizontal and facing front of the robot; positive raises it.
        :param second_stage_angle: desired theta2 in radians, relative to the
            first stage. Zero means the second stage is folded parallel to the
            first stage; positive follows the first stage's direction.
        """
        first_stage_angle_now, second_stage_angle_now = self.getAngles()

        first_stage_pid_output = self._first_stage_pid.calculate(
            first_stage_angle_now, first_stage_angle
        )
        second_stage_pid_output = self._second_stage_pid.calculate(
            second_stage_angle_now, second_stage_angle
        )

        # Feedforward is evaluated at the profile's setpoint (position and
        # velocity), gravity at the measured pose, which is where it acts.
        first_stage_setpoint = self._first_stage_pid.getSetpoint()
        second_stage_setpoint = self._second_stage_pid.getSetpoint()

        first_stage_gravity, second_stage_gravity = gravity_voltages(
            first_stage_angle_now, second_stage_angle_now
        )

        first_stage_ff_output = (
            self._first_stage_feedforward.calculate(
                first_stage_setpoint.position, first_stage_setpoint.velocity
            )
            + first_stage_gravity
        )
        second_stage_ff_output = (
            self._second_stage_feedforward.calculate(
                second_stage_setpoint.position, second_stage_setpoint.velocity
            )
            + second_stage_gravity
        )

        self._first_stage_last_pid = first_stage_pid_output
        self._first_stage_last_ff = first_stage_ff_output
        self._first_stage_last_voltage = first_stage_pid_output + first_stage_ff_output
        self._second_stage_last_pid = second_stage_pid_output
        self._second_stage_last_ff = second_stage_ff_output
        self._second_stage_last_voltage = (
            second_stage_pid_output + second_stage_ff_output
        )

        self._setVoltages(
            self._first_stage_last_voltage,
            self._second_stage_last_voltage,
        )

    def _setVoltages(
        self, first_stage_voltage: float, second_stage_voltage: float
    ) -> None:
        """
        set voltage for motors powering the first and second stage of the arm
        """
        for motor in self._first_stage_arm_motors:
            motor.setVoltage(first_stage_voltage)

        for motor in self._second_stage_arm_motors:
            motor.setVoltage(second_stage_voltage)

    def publishTelemetry(self) -> None:
        """
        publish both stages' state, the profile setpoints, and the Mechanism2d
        """
        first_stage_angle, second_stage_angle = self.getAngles()
        first_stage_velocity, second_stage_velocity = self.getVelocities()
        first_stage_setpoint = self._first_stage_pid.getSetpoint()
        second_stage_setpoint = self._second_stage_pid.getSetpoint()

        # Green ligaments follow the measured pose, red the profile setpoints.
        self._first_stage_ligament.setAngle(math.degrees(first_stage_angle))
        self._second_stage_ligament.setAngle(math.degrees(second_stage_angle))
        self._first_stage_setpoint_ligament.setAngle(
            math.degrees(first_stage_setpoint.position)
        )
        self._second_stage_setpoint_ligament.setAngle(
            math.degrees(second_stage_setpoint.position)
        )

        joints = (
            (
                "First Stage",
                first_stage_angle,
                first_stage_velocity,
                first_stage_setpoint,
                self._first_stage_last_voltage,
                self._first_stage_last_pid,
                self._first_stage_last_ff,
                self._first_stage_pid.atGoal(),
            ),
            (
                "Second Stage",
                second_stage_angle,
                second_stage_velocity,
                second_stage_setpoint,
                self._second_stage_last_voltage,
                self._second_stage_last_pid,
                self._second_stage_last_ff,
                self._second_stage_pid.atGoal(),
            ),
        )

        for (
            name,
            angle,
            velocity,
            setpoint,
            voltage,
            pid_output,
            ff_output,
            at_goal,
        ) in joints:
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Angle (deg)", math.degrees(angle)
            )
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Setpoint (deg)", math.degrees(setpoint.position)
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} Velocity (rad/s)", velocity)
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Setpoint Velocity (rad/s)", setpoint.velocity
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} Voltage (V)", voltage)
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} PID Output (V)", pid_output
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} FF Output (V)", ff_output)
            wpilib.SmartDashboard.putBoolean(f"Arm/{name} At Goal", at_goal)

    def getAngles(self) -> tuple[float, float]:
        """
        return (first stage angle, second stage angle) in radians
        """
        angle1 = (
            self._first_stage_absolute_encoder.getPosition()
            * ArmConstants.kAbsEncoderPosistionConversionFactor
        )
        angle2 = (
            self._second_stage_absolute_encoder.getPosition()
            * ArmConstants.kAbsEncoderPosistionConversionFactor
        )
        return angle1, angle2

    def getVelocities(self) -> tuple[float, float]:
        """
        return (first stage velocity, second stage velocity) in radians/s
        """
        omega1 = (
            self._first_stage_absolute_encoder.getVelocity()
            * ArmConstants.kAbsEncoderVelocityConversionFactor
        )
        omega2 = (
            self._second_stage_absolute_encoder.getVelocity()
            * ArmConstants.kAbsEncoderVelocityConversionFactor
        )
        return omega1, omega2

    def getFirstStageMotors(self) -> list[rev.SparkMax]:
        """Return the first stage Spark MAX controllers (simulation access)."""
        return self._first_stage_arm_motors

    def getSecondStageMotors(self) -> list[rev.SparkMax]:
        """Return the second stage Spark MAX controllers (simulation access)."""
        return self._second_stage_arm_motors

    def getFirstStagePid(self) -> ProfiledPIDControllerRadians:
        """Return the first stage profiled position controller."""
        return self._first_stage_pid

    def getSecondStagePid(self) -> ProfiledPIDControllerRadians:
        """Return the second stage profiled position controller."""
        return self._second_stage_pid

    def grabGamePiece(self) -> commands2.Command:
        return commands2.StartEndCommand(onInit=lambda: self._grabbermotor.set(1), onEnd=lambda: self._grabbermotor.set(0)).withTimeout(1.0)
    
    def releaseGamePiece(self) -> commands2.Command:
            return commands2.StartEndCommand(onInit=lambda: self._grabbermotor.set(-1), onEnd=lambda: self._grabbermotor.set(0)).withTimeout(1.0)

    def extendArm(self) -> commands2.Command:
        pass

    def retractArm(self) -> commands2.Command:
        pass