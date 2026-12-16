"""Two-stage arm (shoulder + elbow) using Level 1 control.

Control structure per joint, from docs/arm-control.md section 4:

    V = kS*sign(qdot) + kV*qdot_setpoint + gravity(q) + PID(q_d - q)

The feedforward predicts the torque the motion needs and the profiled PID
corrects the residual. Each loop runs here on the roboRIO and outputs a
voltage; the Spark MAX onboard controller is not used.

The loop runs in `periodic()` at the scheduler rate, so it keeps running no
matter which command owns the arm. Commands move the arm by calling
`setGoal()`, and finish by waiting for `atGoal()`.

The gravity term is the two-link model, so the shoulder feedforward depends
on the elbow angle and vice versa:

    V1_gravity = kGa*cos(theta1) + kGb*cos(theta1 + theta2)
    V2_gravity = kG *cos(theta1 + theta2)

Hardware angle convention: the first-stage absolute encoder reads theta1, but
the mounted second-stage encoder reads the absolute angle of link 2 with
respect to the robot base, phi2 = theta1 + theta2. `getAngles()` and
`getVelocities()` subtract the first stage so the rest of the subsystem works
in the relative elbow coordinate theta2 used by the model and Mechanism2d.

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
    first_stage_angle: float,
    second_stage_angle: float,
    *,
    first_stage_g1: float | None = None,
    first_stage_g2: float | None = None,
    second_stage_g: float | None = None,
) -> tuple[float, float]:
    """Gravity feedforward voltage for both joints of the two-link arm.

    :param first_stage_angle: theta1 in radians, 0 = horizontal, CCW positive.
    :param second_stage_angle: theta2 in radians relative to link 1, 0 means
        the upper link is collinear with the lower link. This is the derived
        joint angle, not the raw base-absolute second-stage encoder reading.
    :param first_stage_g1: optional shoulder cos(theta1) gain in volts; defaults
        to ``ArmConstants.kFirstStageArmG1``.
    :param first_stage_g2: optional shoulder cos(theta1+theta2) gain in volts;
        defaults to ``ArmConstants.kFirstStageArmG2``.
    :param second_stage_g: optional elbow cos(theta1+theta2) gain in volts;
        defaults to ``ArmConstants.kSecondStageArmG``.
    :return: (first stage, second stage) gravity feedforward voltages, in
        volts. Sign matches a positive voltage raising the link.
    """
    if first_stage_g1 is None:
        first_stage_g1 = ArmConstants.kFirstStageArmG1
    if first_stage_g2 is None:
        first_stage_g2 = ArmConstants.kFirstStageArmG2
    if second_stage_g is None:
        second_stage_g = ArmConstants.kSecondStageArmG

    # The upper link's angle in the world frame is theta1 + theta2, which is
    # what both of its gravity terms depend on.
    absolute_angle = first_stage_angle + second_stage_angle

    first_stage = (
        first_stage_g1 * math.cos(first_stage_angle)
        + first_stage_g2 * math.cos(absolute_angle)
    )
    second_stage = second_stage_g * math.cos(absolute_angle)
    return first_stage, second_stage


class Arm(commands2.Subsystem):
    """Two-stage arm with live SmartDashboard goal/gain tuning."""

    _KEY_FIRST_GOAL = "Arm/First Stage Goal (deg)"
    _KEY_SECOND_GOAL = "Arm/Second Stage Goal (deg)"
    _KEY_FIRST_PID_PREFIX = "PID/Arm First Stage"
    _KEY_SECOND_PID_PREFIX = "PID/Arm Second Stage"
    _KEY_FIRST_FF_PREFIX = "PID/Arm First Stage FF"
    _KEY_SECOND_FF_PREFIX = "PID/Arm Second Stage FF"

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
            arm_config.inverted(True)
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

        # The first-stage encoder measures theta1. The second-stage encoder is
        # mounted to measure link 2's absolute angle in the robot base frame
        # (theta1 + theta2), so getAngles()/getVelocities() subtract the first
        # stage to expose the relative elbow angle theta2.
        # We instantiate the absolute encoders as if they were primary encoders of 2 brushed motors;
        # We do this becuase we don't have alternate encoder adapters.
        # See https://docs.revrobotics.com/rev-crossover-products/sensors/tbe/v1/application-examples#brushed-motors
        self._first_stage_encoder_motor = rev.SparkMax(
            ArmConstants.kFirstStageAbsEncoderID,
            rev.SparkLowLevel.MotorType.kBrushed,
        )
        self._first_stage_absolute_encoder = self._first_stage_encoder_motor.getEncoder()
        self._second_stage_encoder_motor = rev.SparkMax(
            ArmConstants.kSecondStageAbsEncoderID,
            rev.SparkLowLevel.MotorType.kBrushed,
        )
        self._second_stage_absolute_encoder = self._second_stage_encoder_motor.getEncoder()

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

        # Live-tunable two-link gravity gains, seeded from constants. Kept on
        # the subsystem so dashboard tuning can edit them for this session
        # without mutating the class constants.
        self._first_stage_gravity_g1 = ArmConstants.kFirstStageArmG1
        self._first_stage_gravity_g2 = ArmConstants.kFirstStageArmG2
        self._second_stage_gravity_g = ArmConstants.kSecondStageArmG

        # Arrival tolerance used by atGoal() and the per-joint telemetry.
        # The profile controllers are also configured with it for their own
        # atGoal() status displays.
        self._first_stage_pid.setTolerance(ArmConstants.kArrivalToleranceRadians)
        self._second_stage_pid.setTolerance(ArmConstants.kArrivalToleranceRadians)

        # Start the profiles where the arm actually is, so the first command
        # does not try to run a profile from a stale zero.
        self._first_stage_pid.reset(self.getAngles()[0])
        self._second_stage_pid.reset(self.getAngles()[1])

        # self._second_stage_pid.enableContinuousInput(0, 2 * math.pi)

        # Where the arm is trying to be. Seeded from the measured pose so the
        # first control tick holds the arm instead of driving to a stale zero.
        self._goal: tuple[float, float] = self.getAngles()

        # Last commanded values, kept for dashboard tuning.
        self._first_stage_last_pid = 0.0
        self._first_stage_last_ff = 0.0
        self._first_stage_last_voltage = 0.0
        self._second_stage_last_pid = 0.0
        self._second_stage_last_ff = 0.0
        self._second_stage_last_voltage = 0.0

        # Seed the live-tuning dashboard entries. The two goal inputs are in
        # degrees; the gain entries mirror the constants used to build the
        # controllers. updateDashboardTuning() applies edits at 10 Hz.
        first_goal_deg = math.degrees(self._goal[0])
        second_goal_deg = math.degrees(self._goal[1])
        wpilib.SmartDashboard.putNumber(self._KEY_FIRST_GOAL, first_goal_deg)
        wpilib.SmartDashboard.putNumber(self._KEY_SECOND_GOAL, second_goal_deg)
        self._last_first_goal_deg = first_goal_deg
        self._last_second_goal_deg = second_goal_deg

        first_pid_gains = (
            self._first_stage_pid.getP(),
            self._first_stage_pid.getI(),
            self._first_stage_pid.getD(),
        )
        second_pid_gains = (
            self._second_stage_pid.getP(),
            self._second_stage_pid.getI(),
            self._second_stage_pid.getD(),
        )
        self._last_first_pid_gains = first_pid_gains
        self._last_second_pid_gains = second_pid_gains
        self._put_gain_entries(
            self._KEY_FIRST_PID_PREFIX, ("P", "I", "D"), first_pid_gains
        )
        self._put_gain_entries(
            self._KEY_SECOND_PID_PREFIX, ("P", "I", "D"), second_pid_gains
        )

        first_ff_gains = (
            self._first_stage_feedforward.getKs(),
            self._first_stage_feedforward.getKv(),
            self._first_stage_gravity_g1,
            self._first_stage_gravity_g2,
        )
        second_ff_gains = (
            self._second_stage_feedforward.getKs(),
            self._second_stage_feedforward.getKv(),
            self._second_stage_gravity_g,
        )
        self._last_first_ff_gains = first_ff_gains
        self._last_second_ff_gains = second_ff_gains
        self._put_gain_entries(
            self._KEY_FIRST_FF_PREFIX, ("S", "V", "G1", "G2"), first_ff_gains
        )
        self._put_gain_entries(
            self._KEY_SECOND_FF_PREFIX, ("S", "V", "G"), second_ff_gains
        )

        # Mechanism2d: green is where the arm is, red is where the profiles
        # want it. A child ligament's angle is measured relative to its parent,
        # which matches theta2. getAngles() has already converted the
        # base-absolute second-stage encoder reading into that relative elbow
        # angle, so the drawn second-stage angle needs no further conversion.
        # Dimensions are in meters.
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


    def setGoal(
        self, first_stage_angle: float, second_stage_angle: float
    ) -> None:
        """Set where both joints should go. ``periodic`` drives them there.

        This only stores the goal; it commands no voltage. Angles outside the
        mechanical travel are clamped, so a bad constant moves the arm to a
        limit instead of through it.

        :param first_stage_angle: desired theta1 in radians. Zero is the arm
            horizontal and facing front of the robot; positive raises it.
        :param second_stage_angle: desired theta2 in radians, relative to the
            first stage. Zero means the second stage is folded parallel to the
            first stage; positive follows the first stage's direction. This is
            the relative joint coordinate, not the base-absolute encoder angle.
        """
        self._goal = (
            min(
                max(first_stage_angle, ArmConstants.kFirstStageMinAngle),
                ArmConstants.kFirstStageMaxAngle,
            ),
            min(
                max(second_stage_angle, ArmConstants.kSecondStageMinAngle),
                ArmConstants.kSecondStageMaxAngle,
            ),
        )

        # Push the goal into the profiled controllers. The profiles are what
        # generate the motion, so a goal that only lands in self._goal would
        # never move the arm.
        self._first_stage_pid.setGoal(self._goal[0])
        self._second_stage_pid.setGoal(self._goal[1])

    def getGoal(self) -> tuple[float, float]:
        """Return the clamped ``(theta1, theta2)`` goal in radians."""
        return self._goal

    @staticmethod
    def _put_gain_entries(
        prefix: str, labels: tuple[str, ...], gains: tuple[float, ...]
    ) -> None:
        """Publish editable gain entries seeded with the current values."""
        for label, gain in zip(labels, gains):
            wpilib.SmartDashboard.putNumber(f"{prefix}/{label}", gain)

    @staticmethod
    def _read_gain_entries(
        prefix: str,
        labels: tuple[str, ...],
        cached: tuple[float, ...],
    ) -> tuple[float, ...]:
        """Read dashboard gains, falling back to the last applied values."""
        return tuple(
            wpilib.SmartDashboard.getNumber(f"{prefix}/{label}", gain)
            for label, gain in zip(labels, cached)
        )

    def updateDashboardTuning(self) -> None:
        """Apply live SmartDashboard goal and gain edits.

        Call this at a modest rate (10 Hz in robot.py). Goal inputs are in
        degrees and only apply when changed, so normal arm commands such as
        extend/retract are never overwritten by stale dashboard values.
        """
        first_goal_deg = wpilib.SmartDashboard.getNumber(
            self._KEY_FIRST_GOAL, self._last_first_goal_deg
        )
        second_goal_deg = wpilib.SmartDashboard.getNumber(
            self._KEY_SECOND_GOAL, self._last_second_goal_deg
        )
        first_goal_changed = first_goal_deg != self._last_first_goal_deg
        second_goal_changed = second_goal_deg != self._last_second_goal_deg
        if first_goal_changed or second_goal_changed:
            self._last_first_goal_deg = first_goal_deg
            self._last_second_goal_deg = second_goal_deg
            goal_first, goal_second = self._goal
            if first_goal_changed:
                goal_first = math.radians(first_goal_deg)
            if second_goal_changed:
                goal_second = math.radians(second_goal_deg)
            self.setGoal(goal_first, goal_second)
            print(
                "[Arm] Dashboard goal -> first "
                f"{math.degrees(self._goal[0]):.2f} deg, second "
                f"{math.degrees(self._goal[1]):.2f} deg"
            )

        first_pid_gains = self._read_gain_entries(
            self._KEY_FIRST_PID_PREFIX,
            ("P", "I", "D"),
            self._last_first_pid_gains,
        )
        if first_pid_gains != self._last_first_pid_gains:
            self._last_first_pid_gains = first_pid_gains
            self._first_stage_pid.setPID(*first_pid_gains)
            print(f"[Arm] Updated first stage PID to: {first_pid_gains}")

        second_pid_gains = self._read_gain_entries(
            self._KEY_SECOND_PID_PREFIX,
            ("P", "I", "D"),
            self._last_second_pid_gains,
        )
        if second_pid_gains != self._last_second_pid_gains:
            self._last_second_pid_gains = second_pid_gains
            self._second_stage_pid.setPID(*second_pid_gains)
            print(f"[Arm] Updated second stage PID to: {second_pid_gains}")

        first_ff_gains = self._read_gain_entries(
            self._KEY_FIRST_FF_PREFIX,
            ("S", "V", "G1", "G2"),
            self._last_first_ff_gains,
        )
        if first_ff_gains != self._last_first_ff_gains:
            self._last_first_ff_gains = first_ff_gains
            kS, kV, kG1, kG2 = first_ff_gains
            self._first_stage_feedforward.setKs(kS)
            self._first_stage_feedforward.setKv(kV)
            self.setFirstStageGravityGains(kG1, kG2)
            print(f"[Arm] Updated first stage FF to: {first_ff_gains}")

        second_ff_gains = self._read_gain_entries(
            self._KEY_SECOND_FF_PREFIX,
            ("S", "V", "G"),
            self._last_second_ff_gains,
        )
        if second_ff_gains != self._last_second_ff_gains:
            self._last_second_ff_gains = second_ff_gains
            kS, kV, kG = second_ff_gains
            self._second_stage_feedforward.setKs(kS)
            self._second_stage_feedforward.setKv(kV)
            self.setSecondStageGravityGain(kG)
            print(f"[Arm] Updated second stage FF to: {second_ff_gains}")

    @staticmethod
    def _within_arrival_tolerance(angle: float, goal: float) -> bool:
        return abs(angle - goal) <= ArmConstants.kArrivalToleranceRadians

    def atGoal(self) -> bool:
        """True when both measured joints are within arrival tolerance."""
        first_stage_angle, second_stage_angle = self.getAngles()
        return self._within_arrival_tolerance(
            first_stage_angle, self._goal[0]
        ) and self._within_arrival_tolerance(second_stage_angle, self._goal[1])

    def goTo(
        self, first_stage_angle: float, second_stage_angle: float
    ) -> commands2.Command:
        """Command that drives the arm to a pose and ends when it arrives.

        The control loop lives in ``periodic``, so this command only sets the
        goal: it executes nothing. It requires the arm so nothing else can
        re-goal it mid-move, and it ends on ``atGoal`` or the safety timeout.
        """
        return commands2.FunctionalCommand(
            lambda: self.setGoal(first_stage_angle, second_stage_angle),
            lambda: None,
            lambda _: None,
            self.atGoal,
            self,
        ).withTimeout(ArmConstants.kMoveTimeoutSeconds)

    def periodic(self) -> None:
        """Run the arm control loop once per scheduler tick.

        This is the only place that commands arm voltage, and the scheduler
        calls it every tick no matter which command (if any) owns the arm.
        Putting the loop in a default command instead would let any command
        requiring the arm preempt it, which stops the loop and leaves the arm
        on a stale voltage mid-move.
        """
        if not wpilib.DriverStation.isEnabled():
            # Park the profiles on the measured pose while disabled: no
            # voltage, no setpoint windup, and the first tick after enable
            # profiles from where the arm actually is instead of jumping to a
            # setpoint that moved on without it.
            first_stage_angle, second_stage_angle = self.getAngles()
            self._first_stage_pid.reset(first_stage_angle)
            self._second_stage_pid.reset(second_stage_angle)
            return

        self._runControlLoop()

    def _runControlLoop(self) -> None:
        """One control tick toward ``_goal``: profile, feedforward, feedback."""
        first_stage_angle_now, second_stage_angle_now = self.getAngles()

        first_stage_pid_output = self._first_stage_pid.calculate(
            first_stage_angle_now
        )
        second_stage_pid_output = self._second_stage_pid.calculate(
            second_stage_angle_now
        )

        # Feedforward is evaluated at the profile's setpoint (position and
        # velocity), gravity at the measured pose, which is where it acts.
        first_stage_setpoint = self._first_stage_pid.getSetpoint()
        second_stage_setpoint = self._second_stage_pid.getSetpoint()

        first_stage_gravity, second_stage_gravity = gravity_voltages(
            first_stage_angle_now,
            second_stage_angle_now,
            first_stage_g1=self._first_stage_gravity_g1,
            first_stage_g2=self._first_stage_gravity_g2,
            second_stage_g=self._second_stage_gravity_g,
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

        first_pid_output, first_ff_output, first_voltage = (
            self.getFirstStageOutputs()
        )
        second_pid_output, second_ff_output, second_voltage = (
            self.getSecondStageOutputs()
        )

        joints = (
            (
                "First Stage",
                first_stage_angle,
                first_stage_velocity,
                first_stage_setpoint,
                first_voltage,
                first_pid_output,
                first_ff_output,
                self._within_arrival_tolerance(
                    first_stage_angle, self._goal[0]
                ),
            ),
            (
                "Second Stage",
                second_stage_angle,
                second_stage_velocity,
                second_stage_setpoint,
                second_voltage,
                second_pid_output,
                second_ff_output,
                self._within_arrival_tolerance(
                    second_stage_angle, self._goal[1]
                ),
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
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Error (deg)",
                math.degrees(setpoint.position - angle),
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} Velocity (rad/s)", velocity)
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Setpoint Velocity (rad/s)", setpoint.velocity
            )
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} Velocity Error (rad/s)",
                setpoint.velocity - velocity,
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} Voltage (V)", voltage)
            wpilib.SmartDashboard.putNumber(
                f"Arm/{name} PID Output (V)", pid_output
            )
            wpilib.SmartDashboard.putNumber(f"Arm/{name} FF Output (V)", ff_output)
            wpilib.SmartDashboard.putBoolean(f"Arm/{name} At Goal", at_goal)

        wpilib.SmartDashboard.putNumber("Arm/Grabber Motor Velocity (rpm)", self._grabbermotor.getEncoder().getVelocity())

    def getAngles(self) -> tuple[float, float]:
        """Return (first stage angle, second stage relative angle) in radians.

        The second-stage absolute encoder measures the absolute angle of link 2
        with respect to the robot base, i.e. ``theta1 + theta2``. Subtract the
        first-stage angle to recover the elbow joint angle ``theta2`` relative
        to link 1 that the controller, gravity model and Mechanism2d use.
        """
        angle1 = (
            self._first_stage_absolute_encoder.getPosition()
            * ArmConstants.kAbsEncoderPosistionConversionFactor1
        )
        absolute_angle2 = (
            self._second_stage_absolute_encoder.getPosition()
            * ArmConstants.kAbsEncoderPosistionConversionFactor2
        )
        angle2 = absolute_angle2 - angle1
        return angle1, angle2

    def getVelocities(self) -> tuple[float, float]:
        """Return (first stage, second stage relative) velocities in rad/s.

        The second-stage encoder reports the absolute angular velocity of link
        2, so subtract the first-stage angular velocity for the elbow rate.
        """
        omega1 = (
            self._first_stage_absolute_encoder.getVelocity()
            * ArmConstants.kAbsEncoderVelocityConversionFactor1
        )
        absolute_omega2 = (
            self._second_stage_absolute_encoder.getVelocity()
            * ArmConstants.kAbsEncoderVelocityConversionFactor2
        )
        omega2 = absolute_omega2 - omega1
        return omega1, omega2

    def getFirstStageMotors(self) -> list[rev.SparkMax]:
        """Return the first stage Spark MAX controllers (simulation access)."""
        return self._first_stage_arm_motors

    def getSecondStageMotors(self) -> list[rev.SparkMax]:
        """Return the second stage Spark MAX controllers (simulation access)."""
        return self._second_stage_arm_motors

    def getFirstStageEncoderMotor(self) -> rev.SparkMax:
        """Return the Spark MAX acting as the first-stage encoder (simulation access)."""
        return self._first_stage_encoder_motor

    def getSecondStageEncoderMotor(self) -> rev.SparkMax:
        """Return the Spark MAX acting as the second-stage encoder (simulation access)."""
        return self._second_stage_encoder_motor

    def getGrabberMotor(self) -> rev.SparkMax:
        """Return the grabber Spark MAX controller (simulation access)."""
        return self._grabbermotor

    def getFirstStagePid(self) -> ProfiledPIDControllerRadians:
        """Return the first stage profiled position controller."""
        return self._first_stage_pid

    def getSecondStagePid(self) -> ProfiledPIDControllerRadians:
        """Return the second stage profiled position controller."""
        return self._second_stage_pid

    def getFirstStageFeedforward(self) -> ArmFeedforward:
        """Return the first stage arm feedforward for live tuning."""
        return self._first_stage_feedforward

    def getSecondStageFeedforward(self) -> ArmFeedforward:
        """Return the second stage arm feedforward for live tuning."""
        return self._second_stage_feedforward

    def getFirstStageGravityGains(self) -> tuple[float, float]:
        """Return the live shoulder gravity gains ``(kGa, kGb)`` in volts."""
        return self._first_stage_gravity_g1, self._first_stage_gravity_g2

    def setFirstStageGravityGains(self, kGa: float, kGb: float) -> None:
        """Set the live shoulder gravity gains in volts."""
        self._first_stage_gravity_g1 = kGa
        self._first_stage_gravity_g2 = kGb

    def getSecondStageGravityGain(self) -> float:
        """Return the live elbow gravity gain ``kG`` in volts."""
        return self._second_stage_gravity_g

    def setSecondStageGravityGain(self, kG: float) -> None:
        """Set the live elbow gravity gain in volts."""
        self._second_stage_gravity_g = kG

    def getFirstStageOutputs(self) -> tuple[float, float, float]:
        """Return last first-stage ``(PID, FF, total)`` outputs in volts."""
        return (
            self._first_stage_last_pid,
            self._first_stage_last_ff,
            self._first_stage_last_voltage,
        )

    def getSecondStageOutputs(self) -> tuple[float, float, float]:
        """Return last second-stage ``(PID, FF, total)`` outputs in volts."""
        return (
            self._second_stage_last_pid,
            self._second_stage_last_ff,
            self._second_stage_last_voltage,
        )

    def grabGamePiece(self) -> commands2.Command:
        """Run the gripper inward, then stop. Ends on the grabber timeout."""
        return commands2.StartEndCommand(
            lambda: self._grabbermotor.set(1),
            lambda: self._grabbermotor.set(0),
            self,
        ).withTimeout(ArmConstants.kGrabberTimeoutSeconds)
    
    def releaseGamePiece(self) -> commands2.Command:
        """Run the gripper outward, then stop. Ends on the grabber timeout."""
        return commands2.StartEndCommand(
            lambda: self._grabbermotor.set(-1),
            lambda: self._grabbermotor.set(0),
            self,
        ).withTimeout(ArmConstants.kGrabberTimeoutSeconds)

    def extendArm(self) -> commands2.Command:
        """Drive to the extend pose and end when the arm arrives."""
        return self.goTo(*ArmConstants.kExtendPoseRadians)

    def retractArm(self) -> commands2.Command:
        """Drive to the stow pose and end when the arm arrives."""
        return self.goTo(*ArmConstants.kStowPoseRadians)
