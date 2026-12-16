"""Hardware constants for the MK4i swerve drivetrain and first stage arm.

These values are placeholders based on common MK4i configurations.
Update them to match the actual robot wiring and chosen gear ratio.
"""

import math

from pathplannerlib.path import PathConstraints
from wpimath.geometry import Pose2d, Rotation2d, Translation2d
from wpimath.kinematics import SwerveDrive4Kinematics
from wpimath.units import inchesToMeters


class DriveConstants:
    """Physical and performance constants for the swerve drivetrain."""

    # MK4i L2 is common; change to 8.14 (L1) or 6.12 (L3) if needed.
    kDriveMotorPinionTeeth = 14
    kDriveGearRatio = 6.75  # L2 ratio
    kTurnGearRatio = 150.0 / 7.0  # MK4i steering ratio (~21.43:1)

    # 4" diameter wheels on MK4i.
    kWheelDiameterMeters = inchesToMeters(4.0)
    kWheelCircumferenceMeters = kWheelDiameterMeters * math.pi

    # Convert motor rotations to meters (drive) and radians (turn).
    kDriveEncoderPositionFactor = kWheelCircumferenceMeters / kDriveGearRatio
    kDriveEncoderVelocityFactor = kDriveEncoderPositionFactor / 60.0

    # Chassis dimensions (distance from robot center to each module).
    # These are placeholders; measure the actual robot.
    kTrackWidth = inchesToMeters(22.5)  # left-right
    kWheelBase = inchesToMeters(22.5)   # front-back

    kModuleLocations = (
        Translation2d(kWheelBase / 2.0, kTrackWidth / 2.0),   # front left
        Translation2d(kWheelBase / 2.0, -kTrackWidth / 2.0),  # front right
        Translation2d(-kWheelBase / 2.0, kTrackWidth / 2.0),  # rear left
        Translation2d(-kWheelBase / 2.0, -kTrackWidth / 2.0), # rear right
    )

    kDriveKinematics = SwerveDrive4Kinematics(*kModuleLocations)

    # Driver-oriented speed limits.
    kMaxSpeedMetersPerSecond = 2.0
    kMaxAngularSpeed = 1.0 * math.pi  # rad/s
    kModuleMaxAngularAcceleration = 2.0 * math.pi  # rad/s^2, for the steering profile

    # Slew rate limiters for teleop (optional smoothing).
    kDirectionSlewRate = 1.2  # rad/s
    kMagnitudeSlewRate = 1.8  # percent/s (1 = 100%)
    kRotationalSlewRate = 2.0  # percent/s (1 = 100%)

    # Deadband for driver controller input.
    kDriveDeadband = 0.09

class ArmConstants:
    kFirstStageMotorIDs = [4, 5, 6]
    kFirstStageAbsEncoderID = 14
    kFirstStageGearRatio = 1/60
    kGrabberGearRatio= 7/24

    # TODO: tune all gains below with the real robot or make realistic assumptions with sim
    
    kFirstStageArmP = 2.0
    kFirstStageArmI = 0.0
    kFirstStageArmD = 0.0

    kFirstStageArmS = 0.0
    kFirstStageArmV = 1.0
    kFirstStageArmG1 = 0.2
    kFirstStageArmG2 = 0.2

    kSecondStageMotorIDs = [7, 8, 9]
    kSecondStageAbsEncoderID = 17
    kSecondStageGearRatio = 1/60
    
    kSecondStageArmP = 2.0
    kSecondStageArmI = 0.0
    kSecondStageArmD = 0.0

    kSecondStageArmS = 0.0
    kSecondStageArmV = 1.0
    kSecondStageArmG = 0.2


    kGrabberCanID = 10
    kInvertGrabberMotor = False

    # Simulated free speed used by physics.py to turn the grabber's commanded
    # duty into an encoder velocity. It only affects the dashboard readout, so
    # a plausible placeholder is enough until the real motor is known.
    kGrabberFreeSpeedRpm = 6000.0

    # TODO: confirm on real arm; also confirm if 1st and 2nd stage have the same conversion factor
    # The first-stage encoder reads theta1 from horizontal. The mounted
    # second-stage encoder reads the absolute angle of link 2 with respect to
    # the robot base (theta1 + theta2); Arm.getAngles()/getVelocities()
    # subtract the first stage to get the relative elbow angle/velocity.
    kAbsEncoderPosistionConversionFactor1 = 2 * math.pi / 4
    kAbsEncoderVelocityConversionFactor1 = 2 * math.pi / 4 / 60

    kAbsEncoderPosistionConversionFactor2 = 2 * math.pi / 10
    kAbsEncoderVelocityConversionFactor2 = 2 * math.pi / 10 / 60

    kMotorPosistionConversionFactor = 2 * math.pi * kFirstStageGearRatio

    kMaxAngularSpeed = 0.1 * math.pi  # rad/s
    kModuleMaxAngularAcceleration = 0.2 * math.pi

    # Mechanism mass properties, used by the two-link simulation in physics.py.
    # Each link is modelled as a uniform rod: its centre of mass is at half its
    # length and its inertia about that centre is (1/12) * m * L^2.
    # TODO: replace the second stage numbers with the CAD mass properties.
    kFirstStageArmMassKg = 2.2
    kFirstStageArmLengthMeters = 0.686
    kFirstStageArmCenterOfMassMeters = kFirstStageArmLengthMeters / 2.0
    kFirstStageArmInertiaKgMetersSquared = (
        kFirstStageArmMassKg * kFirstStageArmLengthMeters**2 / 12.0
    )
    kFirstStageArmEfficiency = 0.85
    kFirstStageArmDamping = 0.05  # N*m*s/rad, viscous friction at the pivot

    kSecondStageArmMassKg = 2.0
    kSecondStageArmLengthMeters = 0.4
    kSecondStageArmCenterOfMassMeters = kSecondStageArmLengthMeters / 2.0
    kSecondStageArmInertiaKgMetersSquared = (
        kSecondStageArmMassKg * kSecondStageArmLengthMeters**2 / 12.0
    )
    kSecondStageArmEfficiency = 0.85
    kSecondStageArmDamping = 0.05  # N*m*s/rad, viscous friction at the elbow

    # Mechanical joint travel, in radians. First stage theta1 is measured from
    # horizontal; second stage limits bound the relative elbow angle theta2
    # (relative to link 1), not the base-absolute encoder reading. One encoder
    # turn maps to kAbsEncoderPosistionConversionFactor{1,2} radians of arm travel,
    # so the real arm must stay below the wrap point (or the encoder needs a
    # zero offset).
    kFirstStageMinAngle = math.radians(-105)
    kFirstStageMaxAngle = math.radians(150)

    # TODO: placeholder second stage travel; measure it from the CAD and keep
    # the absolute encoder readings inside the wrap range, not just theta2.
    kSecondStageMinAngle = math.radians(-440)
    kSecondStageMaxAngle = math.radians(260)

    # Preset joint poses as (first stage theta1, relative second stage theta2)
    # in radians. Hardcoded from the old teleop bindings; retune once the
    # mechanism is measured.
    kExtendPoseRadians = (math.radians(35.0), math.radians(-45.0))
    kStowPoseRadians = (math.radians(90.0), math.radians(-90.0))

    # A joint counts as "arrived" within this distance of its goal. This is
    # the window a goTo command ends on, so it decides how exact a pose is.
    kArrivalToleranceRadians = math.radians(3.0)

    # Safety net for a blocked move: a goTo command gives up after this long,
    # so an arm that cannot reach its goal can never hang an autonomous.
    # 40s timeout for low speed testing
    kMoveTimeoutSeconds = 40.0

    # How long the gripper runs per grab/release, before its command ends.
    kGrabberTimeoutSeconds = 1.0


class ModuleConstants:
    """Per-module constants (Spark MAX CAN IDs, PID gains, offsets)."""

    # Order must match DriveConstants.kModuleLocations:
    # front left, front right, rear left, rear right.
    kDriveMotorCanIds = (11, 21, 41, 31)
    kTurnMotorCanIds = (12, 22, 42, 32)

    # CTRE CANcoder CAN IDs for the azimuth absolute encoders, same order.
    kTurnCanCoderIds = (13, 23, 43, 33)

    # CANcoder rotations per full azimuth revolution (MK4i kit is 1:1).
    kTurnCanCoderGearRatio = 1.0

    # Azimuth motor direction. Matches last year's Java swerve (all modules
    # inverted) so positive voltage and positive CANcoder share a direction.
    kTurnMotorInverted = True

    # Absolute encoder zero offsets, in radians.
    # Calibrate each module so that wheel-forward gives 0 radians.
    # If your calibration tool reports rotations [0, 1), multiply by 2*pi.
    kAngularOffsets = (math.pi, 0.0, math.pi, 0.0)

    # Drive motor velocity loop gains. The loop now runs on the roboRIO and
    # outputs a voltage, so it needs a feedforward (S/V/A) in addition to PID.
    kDriveP = 1.0
    kDriveI = 0.0
    kDriveD = 0.0
    kDriveS = 0.154     # volts
    kDriveV = 2.550     # volt-seconds per meter
    kDriveA = 0.456     # volt-seconds^2 per meter

    # Azimuth steering PID gains and feedforward, carried over from last
    # year's Java swerve that steered correctly.
    kTurnP = 2.1
    kTurnI = 0.0
    kTurnD = 0.0
    kTurnS = 0.09    # volts
    kTurnV = 0.37035  # volt-seconds per radian
    kTurnA = 0.0   # volt-seconds^2 per radian

    # Current limits.
    kDriveCurrentLimit = 50  # amps
    kTurnCurrentLimit = 20   # amps


class VisionConstants:
    """Limelight MegaTag2 localization settings."""

    # Each entry is (NetworkTables table name, camera IP). These names are
    # the "NetworkTables Name" values currently configured on the cameras.
    # The field map and the camera's robot-space pose (LL Forward/Right/Up/
    # Roll/Pitch/Yaw) must also be configured in each camera's web UI.
    kLimelights = (
        ("limelight-left", "10.83.26.17"),
        ("limelight-front", "10.83.26.18"),
        ("limelight-right", "10.83.26.19"),
    )

    # The yaw sent to MegaTag2 is CCW-positive and 0 degrees must point along
    # the loaded .fmap's +x axis (the red alliance wall on a standard FRC
    # map). Zero the NavX in that orientation at startup.
    # MegaTag2 estimates are not trusted while the robot spins faster than
    # this. NavX getRate() is in degrees per second.
    kMaxAngularVelocityDps = 360.0

    # Docs recommendation: trust vision translation, but not its heading.
    # MegaTag2 heading comes from the gyro sent in robot_orientation_set.
    kVisionStdDevs = (0.7, 0.7, 9999999.0)


class SteeringSysIdConstants:
    """Steering (azimuth) SysId configuration.

    Run these tests with the robot on blocks: the wheels must be off the
    ground so the modules can pivot without tire scrub. A 21.43:1 NEO 550 can
    spin a module very fast, and there is no hard stop, so both tests are
    deliberately short. Each forward/reverse pair roughly unwinds the module,
    keeping cable twist to about one to two revolutions per test.
    """

    kMechanismName = "steering"

    # Conservative ramp and step; see the class docstring for why.
    kRampRate = 0.7  # volts per second
    kStepVoltage = 7.0  # volts, dynamic test
    kTimeout = 5.0  # seconds, backstop for either routine

    # Per-test limits; the shorter of these and kTimeout wins.
    kQuasistaticDuration = 3.0  # seconds, reaches about 1.8 V
    kDynamicDuration = 1.5  # seconds

    # A test may start only when the drive wheels and steering axes are
    # essentially stationary.
    kMaxStartDriveSpeedMetersPerSecond = 0.1
    kMaxStartSteeringSpeedTurnsPerSecond = 0.1


class AutoConstants:
    """PathPlanner autonomous configuration."""

    # Name of the auto routine stored in deploy/pathplanner/autos.
    kAutoName = "Arm Auto"

    # Path names (without the .path extension) used by the live PID tuning
    # commands in commands/tune_path_pid.py.
    kTuneTranslationPathName = "Tune Translatoin PID"
    kTuneRotationPathName = "Tune Rotational PID"

    # Holonomic path-following gains. Translation is in meters per second,
    # rotation in radians per second. Start P-only and tune on the real robot.
    kTranslationP = 2.5
    kTranslationI = 0.5
    kTranslationD = 0.1
    kRotationP = 2.0
    kRotationI = 0.0
    kRotationD = 0.0

    # On-the-fly pathfinding limits (m/s, m/s^2, rad/s, rad/s^2).
    kPathfindingConstraints = PathConstraints(
        DriveConstants.kMaxSpeedMetersPerSecond,
        DriveConstants.kMaxSpeedMetersPerSecond,
        DriveConstants.kMaxAngularSpeed,
        DriveConstants.kMaxAngularSpeed,
    )

    # Pose the X button drives to, using the blue-alliance field origin.
    kDriveToOriginPose = Pose2d(0.0, 0.0, Rotation2d(math.pi))

    # Where "Arm Auto Path 1" ends (deploy/pathplanner/paths). The "Align"
    # named command closes the last few centimetres the path follower leaves.
    kArmAlignPose = Pose2d(1.66, -0.5, Rotation2d.fromDegrees(-90.0))


class OIConstants:
    """Operator interface constants."""

    # The "port" id that pop up in driver station
    kDriverControllerPort = 0
