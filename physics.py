"""pyfrc physics engine for the MK4i swerve chassis, two-link arm, and grabber.

Drives the simulated robot from commanded chassis speeds and updates the Spark
MAX encoders, CANcoders, and NavX yaw so odometry matches physics. Integrates
the coupled two-link arm from commanded motor voltages and mirrors grabber duty
into the grabber encoder velocity.
"""

import math
import typing

import rev
import wpilib
import wpilib.simulation
from phoenix6.hardware import CANcoder
from pyfrc.physics.core import PhysicsInterface
from wpimath.geometry import Rotation2d
from wpimath.kinematics import SwerveModuleState
from wpimath.system.plant import DCMotor

from constants import (
    ArmConstants,
    ArmExperimentConstants,
    DriveConstants,
    Joint,
    ModuleConstants,
    Peaks,
)
from subsystems.arm_profile import Brake, Leg, Qualification, effort, reserve

if typing.TYPE_CHECKING:
    from robot import Robot


class _ModuleSim:
    """Helper that updates one module's simulated encoders."""

    def __init__(
        self,
        drive_motor: rev.SparkMax,
        turn_coder: CANcoder,
        angular_offset: float,
    ) -> None:
        self.drive_encoder_sim = rev.SparkRelativeEncoderSim(drive_motor)
        self.turn_sim = turn_coder.sim_state
        self.angular_offset = angular_offset
        self.last_turn_angle = 0.0
        self.drive_distance = 0.0

    def update(self, state: SwerveModuleState, dt: float) -> None:
        """Advance simulated drive and steering encoders for dt seconds."""
        # Match SwerveModule.optimize() so simulated angle does not flip by pi.
        target = SwerveModuleState(state.speed, state.angle)
        target.optimize(Rotation2d(self.last_turn_angle))

        wheel_angle = target.angle.radians()

        if dt > 0.0:
            turn_velocity = _wrap_angle(wheel_angle - self.last_turn_angle) / dt
        else:
            turn_velocity = 0.0
        self.last_turn_angle = wheel_angle

        # CANcoder reports (wheel_angle + angular_offset) in rotations.
        absolute_position = _wrap_angle(wheel_angle + self.angular_offset)
        self.turn_sim.set_raw_position(absolute_position / (2.0 * math.pi))
        self.turn_sim.set_velocity(turn_velocity / (2.0 * math.pi))

        # Integrate drive wheel distance.
        self.drive_distance += target.speed * dt
        self.drive_encoder_sim.setPosition(self.drive_distance)
        self.drive_encoder_sim.setVelocity(target.speed)


def _wrap_angle(angle: float) -> float:
    """Wrap an angle to the interval [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


# Sub-steps per 20 ms robot tick so the light elbow link stays numerically stable.
_ARM_SUBSTEPS = 40


class _ArmSim:
    """Coupled two-link uniform-rod arm dynamics (docs/arm/arm-control.md 2.4).

    Solves M(q) * q_ddot = tau - C(q, q_dot) * q_dot - G(q) - friction, with
    theta1 CCW from horizontal and theta2 relative to link 1.
    """

    def __init__(
        self,
        theta1: float = ArmConstants.kFirstStageHomeAngle,
        theta2: float = ArmConstants.kSecondStageHomeAngle,
    ) -> None:
        self.theta1 = theta1
        self.theta2 = theta2
        self.omega1 = 0.0
        self.omega2 = 0.0
        self._active: Joint | None = None
        self._speed1 = self._speed2 = 0.0
        self._accel1 = self._accel2 = 0.0
        self._outside = False

        # DCMotor.neoVortex(n) combines n identical motors in parallel.
        first_motor = DCMotor.neoVortex(len(ArmConstants.kFirstStageMotorIDs))
        second_motor = DCMotor.neoVortex(len(ArmConstants.kSecondStageMotorIDs))

        self._first_gear_ratio = 1.0 / ArmConstants.kFirstStageGearRatio
        self._second_gear_ratio = 1.0 / ArmConstants.kSecondStageGearRatio

        # Torque at the joint per volt at zero speed.
        self._first_torque_per_volt = (
            self._first_gear_ratio
            * ArmConstants.kFirstStageArmEfficiency
            * first_motor.Kt
            / first_motor.R
        )
        self._second_torque_per_volt = (
            self._second_gear_ratio
            * ArmConstants.kSecondStageArmEfficiency
            * second_motor.Kt
            / second_motor.R
        )

        # Back-EMF acts as viscous damping when the motor is referred to the
        # joint shaft.
        self._first_emf_damping = (
            self._first_gear_ratio**2
            * ArmConstants.kFirstStageArmEfficiency
            * first_motor.Kt**2
            / first_motor.R
        )
        self._second_emf_damping = (
            self._second_gear_ratio**2
            * ArmConstants.kSecondStageArmEfficiency
            * second_motor.Kt**2
            / second_motor.R
        )

        self._m1 = ArmConstants.kFirstStageArmMassKg
        self._m2 = ArmConstants.kSecondStageArmMassKg
        self._l1 = ArmConstants.kFirstStageArmLengthMeters
        self._l2 = ArmConstants.kSecondStageArmLengthMeters
        self._c1 = ArmConstants.kFirstStageArmCenterOfMassMeters
        self._c2 = ArmConstants.kSecondStageArmCenterOfMassMeters
        self._i1 = ArmConstants.kFirstStageArmInertiaKgMetersSquared
        self._i2 = ArmConstants.kSecondStageArmInertiaKgMetersSquared

    def select_fixture(self, active: Joint | None) -> None:
        """Lock the passive joint at rest at home, or release both with None."""
        if active == "elbow":
            if self.theta1 != ArmConstants.kFirstStageHomeAngle or self.omega1 != 0:
                raise ValueError("Shoulder must be stationary at home")
        elif active == "shoulder":
            if self.theta2 != ArmConstants.kSecondStageHomeAngle or self.omega2 != 0:
                raise ValueError("Elbow must be stationary at home")
        elif active is not None:
            raise ValueError(f"Unknown moving joint: {active}")
        self._active = active

    def take_peaks(self) -> Peaks:
        """Drain extrema accumulated across all updates since the last read."""
        peaks = Peaks(
            (self._speed1, self._speed2), (self._accel1, self._accel2), self._outside
        )
        self._speed1 = self._speed2 = 0.0
        self._accel1 = self._accel2 = 0.0
        self._outside = False
        return peaks

    def truth(self, active: Joint) -> tuple[float, float, float]:
        """Return evaluation-only fixture (kV, kA, effective kG) in SI units."""
        m11, _, m22 = self._mass_matrix(math.pi)
        if active == "elbow":
            scale = self._second_torque_per_volt
            damping = self._second_emf_damping + ArmConstants.kSecondStageArmDamping
            inertia = m22
            moment = self._m2 * self._c2
        elif active == "shoulder":
            scale = self._first_torque_per_volt
            damping = self._first_emf_damping + ArmConstants.kFirstStageArmDamping
            inertia = m11
            # The folded elbow's gravity moment opposes the shoulder's.
            moment = self._m1 * self._c1 + self._m2 * (self._l1 - self._c2)
        else:
            raise ValueError(f"Unknown moving joint: {active}")
        return damping / scale, inertia / scale, 9.81 * moment / scale

    def _mass_matrix(self, theta2: float | None = None) -> tuple[float, float, float]:
        """Return ``(M11, M12, M22)``; the matrix is symmetric."""
        cos_theta2 = math.cos(self.theta2 if theta2 is None else theta2)
        m11 = (
            self._i1
            + self._i2
            + self._m1 * self._c1**2
            + self._m2
            * (
                self._l1**2
                + self._c2**2
                + 2.0 * self._l1 * self._c2 * cos_theta2
            )
        )
        m12 = self._i2 + self._m2 * (
            self._c2**2 + self._l1 * self._c2 * cos_theta2
        )
        m22 = self._i2 + self._m2 * self._c2**2
        return m11, m12, m22

    def _coriolis_torque(self) -> tuple[float, float]:
        """Return the velocity-product torque ``C(q, q_dot) * q_dot``."""
        h = self._m2 * self._l1 * self._c2 * math.sin(self.theta2)
        torque1 = -h * (2.0 * self.omega1 * self.omega2 + self.omega2**2)
        torque2 = h * self.omega1**2
        return torque1, torque2

    def _gravity_torque(self) -> tuple[float, float]:
        """Return ``G(q)``, the torque needed to hold each link against gravity."""
        absolute_theta2 = self.theta1 + self.theta2
        torque1 = 9.81 * (
            (self._m1 * self._c1 + self._m2 * self._l1) * math.cos(self.theta1)
            + self._m2 * self._c2 * math.cos(absolute_theta2)
        )
        torque2 = 9.81 * self._m2 * self._c2 * math.cos(absolute_theta2)
        return torque1, torque2

    def update(self, first_voltage: float, second_voltage: float, dt: float) -> None:
        """Advance the arm dynamics by dt seconds using stage voltages (V)."""
        if dt <= 0.0:
            return

        # The Spark MAX cannot apply more than the battery voltage.
        first_voltage = max(-12.0, min(12.0, first_voltage))
        second_voltage = max(-12.0, min(12.0, second_voltage))

        sub_dt = dt / _ARM_SUBSTEPS
        for _ in range(_ARM_SUBSTEPS):
            self._step(first_voltage, second_voltage, sub_dt)

    def _step(self, first_voltage: float, second_voltage: float, dt: float) -> None:
        """One semi-implicit Euler sub-step of the coupled dynamics."""
        m11, m12, m22 = self._mass_matrix()
        coriolis1, coriolis2 = self._coriolis_torque()
        gravity1, gravity2 = self._gravity_torque()

        # Motor torque minus the joint's own viscous friction.
        joint_torque1 = (
            self._first_torque_per_volt * first_voltage
            - (self._first_emf_damping + ArmConstants.kFirstStageArmDamping)
            * self.omega1
        )
        joint_torque2 = (
            self._second_torque_per_volt * second_voltage
            - (self._second_emf_damping + ArmConstants.kSecondStageArmDamping)
            * self.omega2
        )

        generalized_force1 = joint_torque1 - coriolis1 - gravity1
        generalized_force2 = joint_torque2 - coriolis2 - gravity2

        # The fixture supplies the passive reaction torque, leaving one row.
        if self._active == "elbow":
            acceleration1, acceleration2 = 0.0, generalized_force2 / m22
        elif self._active == "shoulder":
            acceleration1, acceleration2 = generalized_force1 / m11, 0.0
        else:
            determinant = m11 * m22 - m12 * m12
            acceleration1 = (
                m22 * generalized_force1 - m12 * generalized_force2
            ) / determinant
            acceleration2 = (
                -m12 * generalized_force1 + m11 * generalized_force2
            ) / determinant

        self.omega1 += acceleration1 * dt
        self.omega2 += acceleration2 * dt
        self.theta1 += self.omega1 * dt
        self.theta2 += self.omega2 * dt

        # Capture overshoot before a mechanical stop erases position and speed.
        self._speed1 = max(self._speed1, abs(self.omega1))
        self._speed2 = max(self._speed2, abs(self.omega2))
        self._accel1 = max(self._accel1, abs(acceleration1))
        self._accel2 = max(self._accel2, abs(acceleration2))
        self._outside |= not (
            ArmConstants.kFirstStageMinAngle <= self.theta1 <= ArmConstants.kFirstStageMaxAngle
            and ArmConstants.kSecondStageMinAngle <= self.theta2 <= ArmConstants.kSecondStageMaxAngle
        )
        if self._active is not None:
            low = ArmExperimentConstants.kMinRadians
            high = ArmExperimentConstants.kMaxRadians
            self._outside |= not (
                low[0] <= self.theta1 <= high[0] and low[1] <= self.theta2 <= high[1]
            )

        # Hard stops at the ends of each joint's travel.
        if self.theta1 <= ArmConstants.kFirstStageMinAngle:
            self.theta1 = ArmConstants.kFirstStageMinAngle
            if self.omega1 < 0.0:
                self.omega1 = 0.0
        elif self.theta1 >= ArmConstants.kFirstStageMaxAngle:
            self.theta1 = ArmConstants.kFirstStageMaxAngle
            if self.omega1 > 0.0:
                self.omega1 = 0.0

        if self.theta2 <= ArmConstants.kSecondStageMinAngle:
            self.theta2 = ArmConstants.kSecondStageMinAngle
            if self.omega2 < 0.0:
                self.omega2 = 0.0
        elif self.theta2 >= ArmConstants.kSecondStageMaxAngle:
            self.theta2 = ArmConstants.kSecondStageMaxAngle
            if self.omega2 > 0.0:
                self.omega2 = 0.0


def _screen_trial(
    active: Joint, kp: float, accel: float, direction: int, release: bool
) -> dict:
    """Exercise a 5°/s round trip or a separate cruise release at 50 Hz."""
    limits = ArmExperimentConstants
    sim = _ArmSim()
    sim.select_fixture(active)
    i = 1 if active == "elbow" else 0
    home = (sim.theta1, sim.theta2)[i]
    target = (limits.kLowerTargetsRadians if direction < 0 else limits.kUpperTargetsRadians)[i]
    speed = limits.kSpeedsRadPerSec[0]
    outbound = Leg(home, target, speed, accel)
    motion: Leg | Brake = outbound
    dt = .02
    tick = start = stable = 0
    consecutive = longest = 0
    peak_speed = peak_accel = 0.0
    reversed_motion = settled = False
    reason = None
    q, v = home, 0.0
    while True:
        t = (tick - start) * dt
        if release and motion is outbound and t >= outbound.ramp + .1:
            motion = Brake(q, v, accel)
            start, t = tick, 0.0
        ref = motion.at(t)
        volts = sum(effort(active, q, ref, kp))
        if not math.isfinite(volts) or abs(volts) >= 12:
            reason = "output"
            break
        sim.update(0 if i else volts, volts if i else 0, dt)
        tick += 1
        peaks = sim.take_peaks()
        peak_speed = max(peak_speed, *peaks.speed)
        peak_accel = max(peak_accel, *peaks.accel)
        q, v = (sim.theta2, sim.omega2) if i else (sim.theta1, sim.omega1)
        room = limits.kMaxRadians[i] - q if v >= 0 else q - limits.kMinRadians[i]
        if peak_accel > limits.kScreenAccelRadPerSecSquared:
            reason = "acceleration"
        elif peak_speed > min(limits.kMaxSpeedRadPerSec, 1.1 * speed):
            reason = "speed"
        elif peaks.outside:
            reason = "position"
        elif room < reserve(v, limits.kStopDelaySeconds, accel):
            reason = "stopping room"
        elif t > motion.duration + 2:
            reason = "settling timeout"
        if reason:
            break

        if motion is outbound:
            consecutive = consecutive + 1 if direction * v >= .9 * speed else 0
            longest = max(longest, consecutive)
        elif not release and direction * v < -speed / 2:
            reversed_motion = True
        # Demand ten consecutive endpoint holds before reversal or completion.
        at_rest = abs(q - ref.q) <= math.radians(.25) and abs(v) <= math.radians(.25)
        stable = stable + 1 if t >= motion.duration and at_rest else 0
        if stable == 10:
            if longest * dt < .1:
                reason = "insufficient coverage"
                break
            if release or motion is not outbound:
                if not release and not reversed_motion:
                    reason = "missing reversal"
                    break
                settled = True
                break
            motion = Leg(target, home, speed, accel)
            start, stable = tick, 0

    return dict(
        accel=accel, direction=direction, release=release, peak_speed=peak_speed,
        peak_accel=peak_accel, at_speed_s=longest * dt,
        reversed=reversed_motion, settled=settled,
        reason=reason, failure_s=tick * dt if reason else None,
    )


def screen(active: Joint, kp: float = 1.0) -> Qualification:
    """Keep all trial evidence through the first feasible acceleration cap."""
    trials = []
    for accel in ArmExperimentConstants.kAccelCapsRadPerSecSquared:
        batch = [
            _screen_trial(active, kp, accel, direction, release)
            for release in (False, True)
            for direction in (-1, 1)
        ]
        trials.extend(batch)
        if all(t["reason"] is None for t in batch):
            return Qualification(active, kp, accel, tuple(trials))
    return Qualification(active, kp, None, tuple(trials))


class PhysicsEngine:
    def __init__(self, physics_controller: PhysicsInterface, robot: "Robot") -> None:
        """Bind simulation handles to the robot's motors and sensors."""
        self.physics_controller = physics_controller
        self.robot = robot
        if getattr(robot, "hardware_sysid", False):
            return  # Dedicated inspection has no chassis or grabber and never runs the plant.

        modules = robot.swerve.getModules()
        self.module_sims = tuple(
            _ModuleSim(
                module.get_drive_motor(),
                module.get_can_coder(),
                ModuleConstants.kAngularOffsets[i],
            )
            for i, module in enumerate(modules)
        )

        # NavX SimDevice is indexed by AHRS port (0 for kMXP_SPI).
        self.gyro_sim = wpilib.simulation.SimDeviceSim(
            "navX-Sensor", robot.swerve.getGyro().getPort()
        )
        self.gyro_yaw = self.gyro_sim.getDouble("Yaw")

        self._first_stage_arm_motor = robot.arm.getFirstStageMotors()[0]
        self._second_stage_arm_motor = robot.arm.getSecondStageMotors()[0]
        self._first_stage_encoder_sim = rev.SparkRelativeEncoderSim(
            self._first_stage_arm_motor
        )
        self._second_stage_encoder_sim = rev.SparkRelativeEncoderSim(
            self._second_stage_arm_motor
        )
        self._arm_sim = _ArmSim()
        self._fixture_session = None

        self._grabber_motor = robot.arm.getGrabberMotor()
        self._grabber_encoder_sim = rev.SparkRelativeEncoderSim(self._grabber_motor)

    def update_sim(self, now: float, tm_diff: float) -> None:
        """Step chassis, arm, and grabber physics for tm_diff seconds."""
        if getattr(self.robot, "hardware_sysid", False):
            return
        enabled = wpilib.DriverStation.isEnabled()

        # Mirror grabber duty to encoder RPM; zero it while disabled.
        self._grabber_encoder_sim.setVelocity(
            self._grabber_motor.get() * ArmConstants.kGrabberFreeSpeedRpm
            if enabled
            else 0.0
        )

        session = self.robot.arm._session
        if session is not self._fixture_session:
            self._fixture_session = session
            self._arm_sim.select_fixture(None)
            self._arm_sim.take_peaks()
            if session:
                # cos(pi/2) leaves ~1e-17 rad/s at exact unpowered home.
                if session.controller.active == "elbow" and abs(self._arm_sim.omega1) < 1e-14:
                    self._arm_sim.omega1 = 0.
                if session.controller.active == "shoulder" and abs(self._arm_sim.omega2) < 1e-14:
                    self._arm_sim.omega2 = 0.
                try:
                    self._arm_sim.select_fixture(session.controller.active)
                except ValueError:
                    # An off-home fixture remains unlocked and cannot arm.
                    pass
        if not enabled:
            if session:
                session.disable()
            return

        swerve = self.robot.swerve
        chassis_speeds = swerve.getDesiredChassisSpeeds()

        pose = self.physics_controller.drive(chassis_speeds, tm_diff)

        module_states = DriveConstants.kDriveKinematics.toSwerveModuleStates(
            chassis_speeds
        )
        for module_sim, state in zip(self.module_sims, module_states):
            module_sim.update(state, tm_diff)

        # NavX yaw is CW-positive while WPILib pose rotation is CCW-positive.
        self.gyro_yaw.set(-pose.rotation().degrees())

        first_stage_voltage = (
            self._first_stage_arm_motor.get()
            * self._first_stage_arm_motor.getBusVoltage()
        )
        second_stage_voltage = (
            self._second_stage_arm_motor.get()
            * self._second_stage_arm_motor.getBusVoltage()
        )
        if session:
            powered = (self._first_stage_arm_motor.getBusVoltage() > 0
                       and self._second_stage_arm_motor.getBusVoltage() > 0
                       and math.isfinite(first_stage_voltage) and math.isfinite(second_stage_voltage))
            first_stage_voltage = max(-12., min(12., first_stage_voltage)) if powered else 0.
            second_stage_voltage = max(-12., min(12., second_stage_voltage)) if powered else 0.
            session.applied_input((first_stage_voltage, second_stage_voltage), powered)
        self._arm_sim.update(first_stage_voltage, second_stage_voltage, tm_diff)

        self._first_stage_encoder_sim.setPosition(self._arm_sim.theta1)
        self._first_stage_encoder_sim.setVelocity(self._arm_sim.omega1)
        self._second_stage_encoder_sim.setPosition(self._arm_sim.theta2)
        self._second_stage_encoder_sim.setVelocity(self._arm_sim.omega2)
        if session:
            session.observe(now, self._arm_sim._active == session.controller.active,
                            self._arm_sim.take_peaks())
