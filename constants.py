"""Hardware, vision, SysId, auto, and OI constants (SI units internally)."""

import math
from typing import Literal, NamedTuple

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
    # Startup-only, dedicated build. No drive/auto/debug. No power without reviewed profiles.
    kHardwareSysId = False
    kFirstStageMotorIDs = [4, 5, 6]
    kFirstStageGearRatio = 1/60
    kGrabberGearRatio= 7/24

    # Home pose seeded into the lead Spark MAX relative encoder of each stage:
    # shoulder straight up (pi/2), elbow folded back along link 1 (pi).
    # See docs\cad\preseason-robot-home-posisiton.png
    kFirstStageHomeAngle = math.pi / 2.0
    kSecondStageHomeAngle = math.pi

    # TODO: tune all gains below with the real robot or make realistic assumptions with sim
    
    kFirstStageArmP = 3.0
    kFirstStageArmI = 0.0
    kFirstStageArmD = 0.0

    kFirstStageArmS = 0.5
    kFirstStageArmV = 2.0
    kFirstStageArmG1 = 0.3
    kFirstStageArmG2 = 0.3

    kSecondStageMotorIDs = [7, 8, 9]
    kSecondStageGearRatio = 1/60

    # Motor rotations -> joint radians; motor RPM -> joint rad/s.
    kFirstStageEncoderPositionFactor = 2.0 * math.pi * kFirstStageGearRatio
    kFirstStageEncoderVelocityFactor = kFirstStageEncoderPositionFactor / 60.0
    kSecondStageEncoderPositionFactor = 2.0 * math.pi * kSecondStageGearRatio
    kSecondStageEncoderVelocityFactor = kSecondStageEncoderPositionFactor / 60.0
    
    kSecondStageArmP = 3.0
    kSecondStageArmI = 0.0
    kSecondStageArmD = 0.0

    kSecondStageArmS = 0.5
    kSecondStageArmV = 2.0
    kSecondStageArmG = 0.3


    kGrabberCanID = 10
    kInvertGrabberMotor = False

    # Placeholder free speed for grabber dashboard sim until real motor is known.
    kGrabberFreeSpeedRpm = 6000.0

    kMaxAngularSpeed = 0.1 * math.pi  # rad/s
    kModuleMaxAngularAcceleration = 0.2 * math.pi

    # Uniform-rod mass properties for physics.py (CoM = L/2, I = m*L^2/12).
    # TODO: replace second-stage numbers with CAD values.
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

    # Mechanical travel limits in radians.
    kFirstStageMinAngle = math.radians(25)
    kFirstStageMaxAngle = math.radians(145)

    kSecondStageMinAngle = math.radians(-180)
    kSecondStageMaxAngle = math.radians(540)

    # Preset (theta1, theta2) poses in radians.
    kExtendPoseRadians = (math.radians(45), math.radians(270))
    kStowPoseRadians = (math.radians(90), math.radians(180))

    # Arrival window and safety timeout for Arm.goTo().
    kArrivalToleranceRadians = math.radians(3.0)
    kMoveTimeoutSeconds = 40.0  # long cap for slow-speed testing

    kGrabberTimeoutSeconds = 1.0


Joint = Literal["elbow", "shoulder"]  # Moving joint
Pair = tuple[float, float]  # Shoulder, relative elbow


class Peaks(NamedTuple):
    """Absolute substep maxima (rad/s, rad/s²) and any position excursion."""

    speed: Pair
    accel: Pair
    outside: bool


class ArmExperimentConstants:
    """Simulation-only limits and targets for the home fixtures."""

    kMaxSpeedRadPerSec = math.radians(20)
    kMaxAccelRadPerSecSquared = math.radians(36)
    kScreenAccelRadPerSecSquared = math.radians(32)
    kAccelCapsRadPerSecSquared = tuple(math.radians(a) for a in (20, 10, 5, 2.5))
    kStopDelaySeconds = 0.04
    kStopUncertaintyRadians = math.radians(1)
    kPassiveDriftRadians = math.radians(2)
    kMaxAgeSeconds = .04
    kToleranceRadians = math.radians(.5)
    # Zero-speed reference: even .25 deg/s gives ~110 deg/s² on the locked elbow.
    kStartRadPerSec = math.radians(.05)
    kRestRadPerSec = math.radians(.25)
    kSettleSeconds = .25
    kHoldSeconds = .5
    kCoverageSeconds = .1
    kMaxRequestVolts = 1.
    kTrackingRadians = math.radians(2)
    kOpposingRadPerSec = math.radians(.5)
    kStallCommandRadPerSec = math.radians(2)
    kStallSeconds = .5
    kTimeoutAllowanceSeconds = 2.
    kSpeedsRadPerSec = (math.radians(5), math.radians(10), math.radians(15))
    kMinRadians: Pair = (math.radians(60), math.radians(135))
    kMaxRadians: Pair = (math.radians(120), math.radians(225))
    kLowerTargetsRadians: Pair = (math.radians(70), math.radians(150))
    kUpperTargetsRadians: Pair = (math.radians(110), math.radians(210))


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

    # (NetworkTables name, camera IP). Match names and mount poses in each web UI.
    kLimelights = (
        ("limelight-left", "10.83.26.17"),
        ("limelight-front", "10.83.26.18"),
        ("limelight-right", "10.83.26.19"),
    )

    # Reject MegaTag2 frames above this NavX spin rate (deg/s).
    kMaxAngularVelocityDps = 360.0

    # Trust MegaTag2 translation; ignore its heading since it comes from our gyro.
    kVisionStdDevs = (0.7, 0.7, 9999999.0)


class SteeringSysIdConstants:
    """Short steering SysId limits. Run on blocks; azimuth modules have no hard stop."""

    kMechanismName = "steering"

    kRampRate = 0.7  # V/s
    kStepVoltage = 7.0  # V
    kTimeout = 5.0  # s

    kQuasistaticDuration = 3.0  # s
    kDynamicDuration = 1.5  # s

    # Modules must be stationary before starting a steering test.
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
