"""pyfrc physics engine for the MK4i swerve drivetrain and first stage arm.

The simulation uses the chassis speeds commanded by the SwerveDrive subsystem
(as computed from controller inputs or auto routines) to move the robot on the
simulated field. It also updates the simulated Spark MAX encoders and NavX gyro
so that the robot's odometry tracks the physics pose.

The first stage arm is modelled as a rigid body: commanded motor voltage makes
torque through the gearbox, gravity and damping resist it, and the resulting
angle and velocity are written back to the arm's absolute encoder.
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


class _ArmSim:
    """Rigid-body model of the first stage arm.

    The arm is a uniform rod pivoting at one end: its centre of mass is at
    ``length / 2`` and gravity torque is ``m * g * (length / 2) * cos(angle)``.
    The three NEO Vortex motors are modelled as one combined DC motor behind
    the first stage gearbox, so torque falls off with speed from back-EMF.
    """

    def __init__(self, angle_rad: float = ArmConstants.kFirstStageMinAngle) -> None:
        self.angle = angle_rad
        self.velocity = 0.0

        # DCMotor.neoVortex(n) combines n identical motors in parallel.
        self._motor = DCMotor.neoVortex(len(ArmConstants.kFirstStageMotorIDs))
        self._gear_ratio = 1.0 / ArmConstants.kFirstStageGearRatio
        self._inertia = ArmConstants.kFirstStageArmInertiaKgMetersSquared

        # Peak gravity torque at horizontal (cos(0) = 1), in N*m.
        self._gravity_torque_scale = (
            ArmConstants.kFirstStageArmMassKg
            * 9.81
            * (ArmConstants.kFirstStageArmLengthMeters / 2.0)
        )

        # Torque at the arm per volt at zero speed.
        self._torque_per_volt = (
            self._gear_ratio
            * ArmConstants.kFirstStageArmEfficiency
            * self._motor.Kt
            / self._motor.R
        )

        # Back-EMF acts as viscous damping when the motor is modelled at the
        # arm shaft, and adds to the pivot friction.
        self._damping = (
            self._gear_ratio**2
            * ArmConstants.kFirstStageArmEfficiency
            * self._motor.Kt**2
            / self._motor.R
            + ArmConstants.kFirstStageArmDamping
        )

    def update(self, voltage: float, dt: float) -> None:
        """Advance the arm model one simulation step.

        :param voltage: Voltage commanded to each first stage motor, in volts.
        :param dt: Simulation timestep in seconds.
        """
        if dt <= 0.0:
            return

        # The Spark MAX cannot apply more than the battery voltage.
        voltage = max(-12.0, min(12.0, voltage))

        # Gravity pulls the arm back toward horizontal (angle 0).
        gravity_torque = -self._gravity_torque_scale * math.cos(self.angle)
        drive_torque = self._torque_per_volt * voltage

        # Semi-implicit Euler: put the damping on the right-hand side so the
        # back-EMF term stays stable at the 20 ms robot loop period.
        velocity = (
            self.velocity + dt * (drive_torque + gravity_torque) / self._inertia
        ) / (1.0 + dt * self._damping / self._inertia)

        angle = self.angle + velocity * dt

        # Hard stops at the ends of travel.
        if angle <= ArmConstants.kFirstStageMinAngle:
            angle = ArmConstants.kFirstStageMinAngle
            if velocity < 0.0:
                velocity = 0.0
        elif angle >= ArmConstants.kFirstStageMaxAngle:
            angle = ArmConstants.kFirstStageMaxAngle
            if velocity > 0.0:
                velocity = 0.0

        self.angle = angle
        self.velocity = velocity

    @property
    def encoder_rotations(self) -> float:
        """Arm angle in absolute encoder rotations."""
        return self.angle / ArmConstants.kAbsEncoderPosistionConversionFactor

    @property
    def encoder_rotations_per_second(self) -> float:
        """Arm angular velocity in encoder rotations per second."""
        return self.velocity / ArmConstants.kAbsEncoderVelocityConversionFactor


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

        # First stage arm. The Spark MAX command is read from the first motor
        # and the resulting motion is written back to its absolute encoder.
        # The arm is currently disabled in robot.py, and this model only
        # covers one link, so skip it until the two-stage arm is wired back up.
        self._arm_motor = None
        if getattr(robot, "arm", None) is not None:
            self._arm_motor = robot.arm.getFirstStageMotors()[0]
            self._arm_encoder_sim = rev.SparkAbsoluteEncoderSim(self._arm_motor)
            self._arm_sim = _ArmSim()

    def update_sim(self, now: float, tm_diff: float) -> None:
        """Called every simulation loop to advance physics.

        Args:
            now: Current simulation time in seconds.
            tm_diff: Time elapsed since the last call in seconds.
        """
        if not wpilib.DriverStation.isEnabled():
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

        # First stage arm: advance the rigid-body model with the voltage the
        # subsystem last commanded, then publish the new state to the encoder.
        if self._arm_motor is not None:
            arm_voltage = self._arm_motor.get() * self._arm_motor.getBusVoltage()
            self._arm_sim.update(arm_voltage, tm_diff)
            self._arm_encoder_sim.setPosition(self._arm_sim.encoder_rotations)
            self._arm_encoder_sim.setVelocity(
                self._arm_sim.encoder_rotations_per_second
            )
