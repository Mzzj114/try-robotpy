"""pyfrc physics engine for the MK4i swerve drivetrain and first stage arm.

The simulation uses the chassis speeds commanded by the SwerveDrive subsystem
(as computed from controller inputs or auto routines) to move the robot on the
simulated field. It also updates the simulated Spark MAX encoders and NavX gyro
so that the robot's odometry tracks the physics pose.

The arm is modelled as two coupled rigid links: commanded motor voltage makes
torque through each gearbox, the coupled inertia, gravity and damping resist
it, and the resulting joint state is written back to the two absolute
encoders. The first-stage encoder reads theta1; the mounted second-stage
encoder reads the absolute angle of link 2 in the robot base frame
(theta1 + theta2), so the simulator publishes that sum rather than the
relative elbow angle.

The grabber has no model. Its encoder simply mirrors the commanded duty at
ArmConstants.kGrabberFreeSpeedRpm so the dashboard can show it spinning
before the mechanism is built.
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

from constants import ArmConstants, DriveConstants, ModuleConstants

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
        """Advance encoders to match the commanded module state.

        :param state: Desired wheel speed and angle from kinematics.
        :param dt: Simulation timestep in seconds.
        """
        # Apply the same optimization the real module uses so the simulated
        # wheel angle never jumps by pi.
        target = SwerveModuleState(state.speed, state.angle)
        target.optimize(Rotation2d(self.last_turn_angle))

        wheel_angle = target.angle.radians()

        # Estimate angular velocity from angle change before storing the new
        # angle so we compare against the previous timestep.
        if dt > 0.0:
            turn_velocity = _wrap_angle(wheel_angle - self.last_turn_angle) / dt
        else:
            turn_velocity = 0.0
        self.last_turn_angle = wheel_angle

        # The CANcoder reading equals wheel angle plus the calibration offset
        # (same convention used in SwerveModule.getState). Phoenix reports
        # positions in rotations, so convert from radians.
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


# Number of physics sub-steps per robot loop. The elbow link is light compared
# to the torque behind it, so the coupled model needs a finer step than the
# 20 ms robot period to stay stable.
_ARM_SUBSTEPS = 40


class _ArmSim:
    """Coupled two-link model of the arm.

    Both links are uniform rods, and the state is ``(theta1, theta2)`` with the
    same convention as the subsystem: theta1 is measured from horizontal and
    theta2 is the elbow angle relative to link 1. The mounted second-stage
    encoder measures the absolute angle of link 2 with respect to the robot
    base, so the encoder properties report ``theta1 + theta2`` (and the
    corresponding sum of angular velocities). Each joint is driven by a group
    of NEO Vortex motors behind its gearbox, so torque falls off with speed
    from back-EMF.

    The rigid-body dynamics are the ones written out in
    ``docs/arm-control.md`` section 2.4:

        M(q) * q_ddot = tau - C(q, q_dot) * q_dot - G(q) - friction

    Evaluating ``M`` at the current pose is what makes the elbow's mass affect
    the shoulder and vice versa.
    """

    def __init__(
        self,
        theta1: float = ArmConstants.kFirstStageMinAngle,
        theta2: float = 0.0,
    ) -> None:
        self.theta1 = theta1
        self.theta2 = theta2
        self.omega1 = 0.0
        self.omega2 = 0.0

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

    def _mass_matrix(self) -> tuple[float, float, float]:
        """Return ``(M11, M12, M22)``; the matrix is symmetric."""
        cos_theta2 = math.cos(self.theta2)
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
        """Advance the arm model one simulation step.

        :param first_voltage: Voltage commanded to each first stage motor, V.
        :param second_voltage: Voltage commanded to each second stage motor, V.
        :param dt: Simulation timestep in seconds.
        """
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

        # q_ddot = M^-1 * (tau - C * q_dot - G)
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

    @property
    def first_stage_encoder_rotations(self) -> float:
        """First stage angle in absolute encoder rotations."""
        return self.theta1 / ArmConstants.kAbsEncoderPosistionConversionFactor1

    @property
    def second_stage_encoder_rotations(self) -> float:
        """Absolute link 2 angle in encoder rotations.

        The mounted second-stage encoder measures link 2 with respect to the
        robot base, so it reports ``theta1 + theta2`` rather than the relative
        elbow angle.
        """
        return (
            self.theta1 + self.theta2
        ) / ArmConstants.kAbsEncoderPosistionConversionFactor2

    @property
    def first_stage_encoder_rotations_per_second(self) -> float:
        """First stage angular velocity in encoder rotations per second."""
        return self.omega1 / ArmConstants.kAbsEncoderVelocityConversionFactor1

    @property
    def second_stage_encoder_rotations_per_second(self) -> float:
        """Absolute link 2 angular velocity in encoder rotations per second."""
        return (
            self.omega1 + self.omega2
        ) / ArmConstants.kAbsEncoderVelocityConversionFactor2



class PhysicsEngine:
    def __init__(self, physics_controller: PhysicsInterface, robot: "Robot") -> None:
        """Create the physics engine and keep a reference to the robot.

        Args:
            physics_controller: Interface used to update the simulation field.
            robot: The running robot instance.
        """
        self.physics_controller = physics_controller
        self.robot = robot

        modules = robot.swerve.getModules()
        self.module_sims = tuple(
            _ModuleSim(
                module.get_drive_motor(),
                module.get_can_coder(),
                ModuleConstants.kAngularOffsets[i],
            )
            for i, module in enumerate(modules)
        )

        # The NavX SimDevice is named "navX-Sensor" and indexed by the AHRS
        # port (getPort()). For kMXP_SPI that index is 0.
        self.gyro_sim = wpilib.simulation.SimDeviceSim(
            "navX-Sensor", robot.swerve.getGyro().getPort()
        )
        self.gyro_yaw = self.gyro_sim.getDouble("Yaw")

        # Arm: read the voltage commanded to each stage and write the resulting
        # joint state back to the absolute encoders the control loop reads.
        # The second-stage encoder gets link 2's base-absolute angle
        # (theta1 + theta2), matching how the mechanism is mounted.
        self._first_stage_arm_motor = robot.arm.getFirstStageMotors()[0]
        self._second_stage_arm_motor = robot.arm.getSecondStageMotors()[0]
        self._first_stage_encoder_sim = rev.SparkRelativeEncoderSim(
            robot.arm.getFirstStageEncoderMotor()
        )
        self._second_stage_encoder_sim = rev.SparkRelativeEncoderSim(
            robot.arm.getSecondStageEncoderMotor()
        )
        self._arm_sim = _ArmSim()

        # Grabber: no mechanism model. Its encoder just mirrors the commanded
        # duty so the dashboard shows whether it would be spinning.
        self._grabber_motor = robot.arm.getGrabberMotor()
        self._grabber_encoder_sim = rev.SparkRelativeEncoderSim(self._grabber_motor)

    def update_sim(self, now: float, tm_diff: float) -> None:
        """Called every simulation loop to advance physics.

        Args:
            now: Current simulation time in seconds.
            tm_diff: Time elapsed since the last call in seconds.
        """
        enabled = wpilib.DriverStation.isEnabled()

        # The grabber has no mechanism to integrate, so one sim step is enough:
        # turn the commanded duty into a motor speed. Zero it while disabled
        # because commands stop then and a stale readout would look like spin.
        self._grabber_encoder_sim.setVelocity(
            self._grabber_motor.get() * ArmConstants.kGrabberFreeSpeedRpm
            if enabled
            else 0.0
        )

        if not enabled:
            return

        swerve = self.robot.swerve
        chassis_speeds = swerve.getDesiredChassisSpeeds()

        # Move the physics robot and get its new pose.
        pose = self.physics_controller.drive(chassis_speeds, tm_diff)

        # Update simulated encoders so odometry matches the physics pose.
        module_states = DriveConstants.kDriveKinematics.toSwerveModuleStates(
            chassis_speeds
        )
        for module_sim, state in zip(self.module_sims, module_states):
            module_sim.update(state, tm_diff)

        # Update simulated gyro heading. NavX getAngle() is clockwise-positive
        # degrees, while WPILib is counterclockwise-positive; the robot code
        # negates getAngle(), so we set Yaw to the negative of the CCW pose
        # rotation.
        self.gyro_yaw.set(-pose.rotation().degrees())

        # Arm: advance the coupled two-link model with the voltages the
        # subsystem last commanded, then publish the new state to the encoders.
        first_stage_voltage = (
            self._first_stage_arm_motor.get()
            * self._first_stage_arm_motor.getBusVoltage()
        )
        second_stage_voltage = (
            self._second_stage_arm_motor.get()
            * self._second_stage_arm_motor.getBusVoltage()
        )
        self._arm_sim.update(first_stage_voltage, second_stage_voltage, tm_diff)

        self._first_stage_encoder_sim.setPosition(
            self._arm_sim.first_stage_encoder_rotations
        )
        self._first_stage_encoder_sim.setVelocity(
            self._arm_sim.first_stage_encoder_rotations_per_second
        )
        self._second_stage_encoder_sim.setPosition(
            self._arm_sim.second_stage_encoder_rotations
        )
        self._second_stage_encoder_sim.setVelocity(
            self._arm_sim.second_stage_encoder_rotations_per_second
        )
