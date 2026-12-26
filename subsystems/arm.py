"""Two-stage arm (shoulder + elbow) with roboRIO profiled PID and two-link gravity FF.

Control law per joint (see docs/arm/arm-control.md section 4):
    V = kS*sign(qdot) + kV*qdot_setpoint + gravity(q) + PID(q_d - q)
    V1_gravity = kGa*cos(theta1) + kGb*cos(theta1 + theta2)
    V2_gravity = kG *cos(theta1 + theta2)

ArmFeedforward only handles one cos(angle) term, so it runs with kG = 0 and
gravity_voltages() adds the coupled terms. Both joints read unwrapped radians
from the first motor's Spark MAX relative encoder (1/60 gearbox), seeded at
home (theta1 = 90 deg, theta2 = 180 deg) on startup.
"""

import math
from pathlib import Path
from typing import Callable, TYPE_CHECKING

import commands2
import rev
import wpilib
from wpimath.controller import ArmFeedforward, ProfiledPIDControllerRadians
from wpimath.trajectory import TrapezoidProfileRadians

from constants import ArmConstants, ArmExperimentConstants, ModuleConstants
from subsystems.arm_experiment import Frame, Move
from subsystems.arm_profile import Qualification

if TYPE_CHECKING:
    from subsystems.arm_experiment_sim import SimSession


def gravity_voltages(
    first_stage_angle: float,
    second_stage_angle: float,
    *,
    first_stage_g1: float | None = None,
    first_stage_g2: float | None = None,
    second_stage_g: float | None = None,
) -> tuple[float, float]:
    """Return (first_stage, second_stage) gravity feedforward voltages in volts.

    Angles are in radians. theta1 is measured CCW from horizontal, and theta2
    is relative to link 1 (0 is straight). Optional gain overrides default to
    ArmConstants. Positive voltage raises the link.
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

    def __init__(self, *, capture: bool = False, hardware: bool = False) -> None:
        super().__init__()
        self.hardware = None
        if hardware:
            from subsystems.arm_hardware_io import HardwareIO

            self.hardware = HardwareIO()
            return
        self._capture = capture and wpilib.RobotBase.isSimulation()
        self._session: SimSession | None = None
        self._held: list[Callable[[], bool]] = []
        self._move_button: Callable[[], bool] | None = None
        self._move_down = False
        self._waiting_for_fixture = self._capture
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
            arm_config.setIdleMode(rev.SparkBaseConfig.IdleMode.kCoast)
            arm_config.smartCurrentLimit(ModuleConstants.kDriveCurrentLimit)
            arm_config.encoder.positionConversionFactor(
                ArmConstants.kFirstStageEncoderPositionFactor
            )
            arm_config.encoder.velocityConversionFactor(
                ArmConstants.kFirstStageEncoderVelocityFactor
            )
            self._first_stage_arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters,
            )

        # Seed lead encoders at the assumed home pose for continuous tracking.
        self._first_stage_arm_motors[0].getEncoder().setPosition(
            ArmConstants.kFirstStageHomeAngle
        )

        for canID in ArmConstants.kSecondStageMotorIDs:
            self._second_stage_arm_motors.append(
                rev.SparkMax(canID, rev.SparkLowLevel.MotorType.kBrushless)
            )

            # configuration
            arm_config = rev.SparkMaxConfig()
            arm_config.apply(rev.SparkBaseConfig.Presets.REV_Vortex())
            arm_config.setIdleMode(rev.SparkBaseConfig.IdleMode.kCoast)
            arm_config.inverted(False)
            arm_config.smartCurrentLimit(ModuleConstants.kDriveCurrentLimit)
            arm_config.encoder.positionConversionFactor(
                ArmConstants.kSecondStageEncoderPositionFactor
            )
            arm_config.encoder.velocityConversionFactor(
                ArmConstants.kSecondStageEncoderVelocityFactor
            )
            self._second_stage_arm_motors[-1].configure(
                arm_config,
                rev.ResetMode.kResetSafeParameters,
                rev.PersistMode.kNoPersistParameters,
            )

        self._second_stage_arm_motors[0].getEncoder().setPosition(
            ArmConstants.kSecondStageHomeAngle
        )

        # Use home constants rather than reading back immediately; Spark MAX
        # status frames may not reflect setPosition() yet.
        home_angles = (
            ArmConstants.kFirstStageHomeAngle,
            ArmConstants.kSecondStageHomeAngle,
        )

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

        # kG stays 0 here because gravity_voltages() handles the two-link model.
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

        self._first_stage_gravity_g1 = ArmConstants.kFirstStageArmG1
        self._first_stage_gravity_g2 = ArmConstants.kFirstStageArmG2
        self._second_stage_gravity_g = ArmConstants.kSecondStageArmG

        self._first_stage_pid.setTolerance(ArmConstants.kArrivalToleranceRadians)
        self._second_stage_pid.setTolerance(ArmConstants.kArrivalToleranceRadians)

        self._first_stage_pid.reset(home_angles[0])
        self._second_stage_pid.reset(home_angles[1])

        # self._second_stage_pid.enableContinuousInput(0, 2 * math.pi)

        self._goal: tuple[float, float] = home_angles

        self._first_stage_last_pid = 0.0
        self._first_stage_last_ff = 0.0
        self._first_stage_last_voltage = 0.0
        self._second_stage_last_pid = 0.0
        self._second_stage_last_ff = 0.0
        self._second_stage_last_voltage = 0.0

        self._seedDashboard()
        self._initMechanism(home_angles)

    def _seedDashboard(self) -> None:
        """Replace stale edits with the current goals and gains."""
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

    def _initMechanism(self, home_angles: tuple[float, float]) -> None:
        # Mechanism2d in meters. Green is measured pose, red is profile setpoint.
        # Child ligament angles are relative to their parent, matching theta2.
        first_stage_angle, second_stage_angle = home_angles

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


    def _selectExperiment(self, qualification: Qualification, path: Path) -> bool:
        if (not self._capture or not wpilib.RobotBase.isSimulation()
                or wpilib.DriverStation.isEnabled() or self._session is not None):
            return False
        from subsystems.arm_experiment_sim import SimSession

        try:
            self._session = SimSession(qualification, path)
        except (OSError, RuntimeError, ValueError):
            return False
        self._waiting_for_fixture = False
        return True

    def _exitExperiment(self) -> bool:
        if self._session is None or wpilib.DriverStation.isEnabled():
            return False
        ok = self._session.log.close()
        self._session = None
        first, second = self.getAngles()
        self._first_stage_pid.reset(first)
        self._second_stage_pid.reset(second)
        self.setGoal(first, second)
        self._seedDashboard()
        return ok

    def armExperiment(self) -> bool:
        session = self._session
        if (not session or not session.last or self._held or self._move_down
                or session.peak_fault or not session.authority or not session.locked
                or not session.log.healthy
                or not wpilib.RobotBase.isSimulation() or not wpilib.DriverStation.isEnabled()):
            return False
        sample = session.last.sample
        if wpilib.Timer.getFPGATimestamp() - sample.sensor_t > ArmExperimentConstants.kMaxAgeSeconds:
            return False
        return session.controller.arm(sample)

    def _pressExperiment(self, move: Move, held: Callable[[], bool]) -> bool:
        if not self._session or not held():
            return False
        # Even a rejected press must fall before it can become a fresh edge.
        if any(button is held for button in self._held):
            return False
        accepted = self.requestMove(move)
        self._held.append(held)
        if accepted:
            self._move_button = held
        return accepted

    def requestMove(self, move: Move) -> bool:
        session = self._session
        if (not session or self._held or self._move_down or not wpilib.RobotBase.isSimulation()
                or not wpilib.DriverStation.isEnabled() or not session.authority
                or not session.locked or not session.log.healthy or session.peak_fault):
            return False
        self._move_down = session.controller.press(move)
        return self._move_down

    def releaseMove(self) -> None:
        self._move_down = False
        self._move_button = None
        if self._session:
            self._session.controller.release()

    def lastFrame(self) -> Frame | None:
        return self._session.last if self._session else None

    def setGoal(
        self, first_stage_angle: float, second_stage_angle: float
    ) -> None:
        """Clamp and store (theta1, theta2) goals in radians for periodic().

        theta1 is CCW from horizontal forward. theta2 is relative to link 1
        (0 is straight, pi is folded back).
        """
        if self._session:
            return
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
        """Apply changed SmartDashboard goals (deg) and PID/FF gains at 10 Hz."""
        if self._session or self._waiting_for_fixture:
            return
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
        """Set a joint goal and wait until atGoal() or the move timeout."""
        return commands2.FunctionalCommand(
            lambda: self.setGoal(first_stage_angle, second_stage_angle),
            lambda: None,
            lambda _: None,
            self.atGoal,
            self,
        ).withTimeout(ArmConstants.kMoveTimeoutSeconds)

    def periodic(self) -> None:
        """Step the arm control loop every tick.

        Keeping voltage control here rather than in a default command ensures
        commands that require Arm cannot preempt the loop and leave stale voltage.
        """
        if self.hardware is not None:
            self.hardware.periodic()
            return
        if self._held:
            self._held = [button for button in self._held if button()]
            if self._move_button is not None and not any(
                button is self._move_button for button in self._held
            ):
                self.releaseMove()
        if self._session:
            self._setVoltages(*self._session.tick(
                wpilib.Timer.getFPGATimestamp(), self.getAngles(), self.getVelocities(),
                wpilib.DriverStation.isEnabled() and wpilib.RobotBase.isSimulation()))
            return
        if self._waiting_for_fixture:
            self._setVoltages(0., 0.)
            return
        if not wpilib.DriverStation.isEnabled():
            # Reset profiles to measured angles while disabled to prevent windup
            # and sudden jumps on re-enable.
            first_stage_angle, second_stage_angle = self.getAngles()
            self._first_stage_pid.reset(first_stage_angle)
            self._second_stage_pid.reset(second_stage_angle)
            return

        self._runControlLoop()

    def _runControlLoop(self) -> None:
        """Run one profiled PID + feedforward + gravity tick toward _goal."""
        first_stage_angle_now, second_stage_angle_now = self.getAngles()

        first_stage_pid_output = self._first_stage_pid.calculate(
            first_stage_angle_now
        )
        second_stage_pid_output = self._second_stage_pid.calculate(
            second_stage_angle_now
        )

        # Evaluate velocity FF at the profile setpoint and gravity at measured angles.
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
        """Apply motor voltages to both arm stages."""
        for motor in self._first_stage_arm_motors:
            motor.setVoltage(first_stage_voltage)

        for motor in self._second_stage_arm_motors:
            motor.setVoltage(second_stage_voltage)

    def publishTelemetry(self) -> None:
        """Publish joint state, setpoints, outputs, and Mechanism2d to SmartDashboard."""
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
        """Return unwrapped (theta1, theta2) joint angles in radians from lead encoders."""
        first_stage_angle = (
            self._first_stage_arm_motors[0].getEncoder().getPosition()
        )
        second_stage_angle = (
            self._second_stage_arm_motors[0].getEncoder().getPosition()
        )
        return first_stage_angle, second_stage_angle

    def getVelocities(self) -> tuple[float, float]:
        """Return (theta1, theta2) joint velocities in rad/s from lead encoders."""
        first_stage_velocity = (
            self._first_stage_arm_motors[0].getEncoder().getVelocity()
        )
        second_stage_velocity = (
            self._second_stage_arm_motors[0].getEncoder().getVelocity()
        )
        return first_stage_velocity, second_stage_velocity

    def getFirstStageMotors(self) -> list[rev.SparkMax]:
        """Return the first stage Spark MAX controllers (simulation access)."""
        return self._first_stage_arm_motors

    def getSecondStageMotors(self) -> list[rev.SparkMax]:
        """Return the second stage Spark MAX controllers (simulation access)."""
        return self._second_stage_arm_motors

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
