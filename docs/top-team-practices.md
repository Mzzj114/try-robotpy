# What Top FRC Teams Do That We Don't

What the best teams do in their robot code, what each practice means, why
they do it, and how we could do the same in Python.

- **Researched:** 2026-12-16, against our commit `9186727`.
- **Teams studied:** their public robot code from the 2025–2026 seasons.
  - 254 (Cheesy Poofs)
  - 2910 (Jack in the Bot): 2025 world champions, 2026 Einstein finalists
  - 6328 (Mechanical Advantage): makers of AdvantageKit and AdvantageScope
  - 1678 (Citrus Circuits)
  - 3476 (Code Orange)
- **Not studied:** the 2026 world champions (4065, 4414, 1323). We could not
  find public code for them.
- **Labels:** each item says whether a fact comes from **our code** (file and
  line), from **their code** (a link to the file), or is **general
  knowledge** (not checked against a source; verify it before relying on it).
- **Code samples:** these are sketches. None of them has been run on our
  robot.

This document sits next to
[hardware-abstraction.md](hardware-abstraction.md). Item 17 explains how the
top teams' IO layers relate to the decision made there.

---

## Start here: priority list

Effort: **S** = an afternoon, **M** = a few meetings, **L** = a project.

| # | Practice | Effort | Why it matters |
|---|---|---|---|
| 1 | [Use one field heading everywhere](#1-use-one-field-heading-everywhere) | S | Probably the cause of last year's Limelight pose problem |
| 2 | [Don't slow steering to the robot's spin speed](#2-dont-slow-the-steering-down-to-the-robots-spin-speed) | S | Wheels take about 1 s to turn 90° |
| 3 | [Record every match](#3-record-every-match) | S | Right now a bad match leaves no evidence |
| 4 | [Give PathPlanner the real robot, use all the feedforward](#4-give-pathplanner-the-real-robot-and-use-all-of-the-feedforward) | S | Autos are planned for a lighter robot with different motors |
| 5 | [Trust vision by distance and tag count](#5-trust-vision-by-distance-and-tag-count) | S | A far single tag counts as much as three close tags |
| 6 | [Limit acceleration](#6-limit-acceleration-and-prevent-tipping) | M | Wheel slip, tipping with the arm up, brownouts |
| 7 | [Discretize chassis speeds](#7-discretize-chassis-speeds) | S | Robot drifts sideways when driving and turning at once |
| 8 | [Fix the TurtleMode crash](#8-small-fix-turtlemode) | S | Crashes if anyone binds it |
| 9 | [Run control loops on the motor controller](#9-run-control-loops-on-the-motor-controller) | M | Faster, smoother loops; frees roboRIO time |
| 10 | [Tune CAN status frames, batch sensor reads](#10-tune-can-status-frames-and-batch-sensor-reads) | S | Fresher data, less CAN traffic |
| 11 | [Current limits from wheel slip; brownout handling](#11-current-limits-from-wheel-slip-and-brownout-handling) | M | Less tread wear and fewer brownouts |
| 12 | [Heading hold](#12-heading-hold) | S | Robot stops slowly rotating when nobody touches the stick |
| 13 | [Faster, profiled drive-to-pose](#13-faster-profiled-drive-to-pose) | M | Scoring alignment is a big part of cycle time |
| 14 | [Measure the real wheel radius](#14-measure-the-real-wheel-radius) | S | Odometry distance error grows with tread wear |
| 15 | [Realistic drivetrain simulation](#15-realistic-drivetrain-simulation) | M | Our sim would have caught item 2 |
| 16 | [High-frequency odometry](#16-high-frequency-odometry-later) | L | More consistent odometry; probably wait for SystemCore |
| 17 | [Log replay and IO layers](#17-log-replay-and-io-layers) | L | Re-run a real match through code changes in sim |
| 18 | [One `RobotState` with pose history](#18-one-robotstate-with-pose-history) | M | Latency-correct aiming; fewer subsystem cross-calls |
| 19 | [Superstructure state machine](#19-superstructure-state-machine) | M | Stops mechanisms from colliding as we add them |
| 20 | [Tunable numbers behind a tuning-mode switch](#20-tunable-numbers-behind-a-tuning-mode-switch) | S | Same tuning workflow, safe at competition |
| 21 | [Robot identity (practice vs. competition)](#21-robot-identity-practice-vs-competition-robot) | S | No editing constants before every deploy |
| 22 | [Hardware alerts](#22-hardware-alerts) | S | Drive team sees a dead sensor before the match |
| 23 | [Loop timing](#23-loop-timing) | S | We already hit loop overruns once; Python makes it likelier |
| 24 | [Battery and energy logging](#24-battery-and-energy-logging) | M | Bad batteries cause "random" failures |
| 25 | [Run tests automatically (CI)](#25-run-tests-automatically-ci) | S | Our tests are a strength; make them run every push |
| 26–29 | [Strategy and team process](#part-e--strategy-and-team-process) | — | Most matches are won before the code runs |
| — | [2027 / SystemCore changes](#part-d--2027-systemcore-will-break-our-code) | L | SystemCore is required in 2027; our gyro won't connect |

---

## Part A — Problems in our code that top teams avoid

### 1. Use one field heading everywhere

**What it is.** We have two different "headings":

- **Raw NavX yaw.** Zero is whichever way the robot faced at boot.
- **The pose estimator's heading.** Gyro plus an offset. `resetPose()` changes
  it, for example at the start of every PathPlanner auto.

We use the raw NavX for field-relative driving and for MegaTag2, but
PathPlanner moves only the estimator.

**Why it matters.** MegaTag2 works out the robot's position *using the heading
we send it*. Send the wrong heading and it returns a wrong position that still
looks believable. Both of our autos have `resetOdom: true`. On red, for
example, PathPlanner sets the estimator heading to the flipped start pose
(about 180°) while the NavX still reads whatever it read at boot. From that
moment on, vision measurements are solved with the wrong angle.
[docs/notes.txt:8](notes.txt#L8) lists an unsolved "pose issue with limelight
and odometry" from last year. This is a likely cause, but we haven't
confirmed it on the robot.

**What top teams do.**

- Limelight's own MegaTag2 example sends the **estimator's** heading:
  `SetRobotOrientation("limelight", m_poseEstimator.getEstimatedPosition().getRotation().getDegrees(), 0, 0, 0, 0, 0)`.
  ([Limelight docs](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2))
- 254 drives field-relative from its pose estimate and flips the driver's
  stick on red alliance, because the red driver faces the other way.
  ([254 `DriveMaintainingHeadingCommand.java`, lines 83–84](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L83-L84))
- 6328 keeps a helper for this:
  ([`AllianceFlipUtil.java`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/util/geometry/AllianceFlipUtil.java)).

**What we have.**

- `getRotation2d()` returns the raw NavX:
  [swerve_drive.py:405](../subsystems/swerve_drive.py#L405).
- It's used for MegaTag2
  ([swerve_drive.py:233](../subsystems/swerve_drive.py#L233)) and for
  field-relative driving
  ([swerve_drive.py:424](../subsystems/swerve_drive.py#L424)).
- `resetPose()` never touches the NavX:
  [swerve_drive.py:342](../subsystems/swerve_drive.py#L342).
- No button calls `zeroHeading()`.

**How (sketch).**

```python
def getHeading(self) -> Rotation2d:
    """Field-frame heading: the estimator's rotation, which resetPose() moves."""
    return self.getPose().rotation()

# _update_vision(): send the field heading, not the raw gyro
camera.set_robot_orientation(self.getHeading().degrees())

# drive(): field-relative from the same heading
ChassisSpeeds.fromFieldRelativeSpeeds(x_speed, y_speed, rot, self.getHeading())

# teleop command: the red driver faces -x, so flip the stick
if DriverStation.getAlliance() == DriverStation.Alliance.kRed:
    x, y = -x, -y
```

Replace `zeroHeading()` with a "reset field forward" button. It should call
`resetPose()` with the current translation and a heading facing away from the
driver. The alliance flip only makes sense on a real FRC field. On our custom
`.fmap` practice field, decide which way "forward" is and write it down.

---

### 2. Don't slow the steering down to the robot's spin speed

**What it is.** Each module's steering runs a *profiled* PID: the target
angle moves along a speed-limited path instead of jumping. Our steering
profile uses `DriveConstants.kMaxAngularSpeed` (π rad/s, the limit for
spinning the **whole robot**) and 2π rad/s² acceleration.

**Why it matters.** With those limits, a wheel needs **1.0 s to turn 90°**
(our own math: 0.5 s speeding up, 0.5 s slowing down). Cosine scaling keeps
the wheel slow until it points the right way, so every sharp change of
direction costs up to a second of crawling. From general knowledge, the NEO
550 through 21.43:1 can physically turn the module many times faster than
π rad/s.

**What top teams do.** They run plain position control on steering (usually
on the motor controller, see item 9) with no slow profile. Steering is
expected to follow almost instantly.

**What we have.**

- The profile constraints:
  [swerve_module.py:108-116](../subsystems/swerve_module.py#L108-L116),
  using the chassis constant at
  [line 113](../subsystems/swerve_module.py#L113).
- The sim hides the problem: [physics.py:384-387](../physics.py#L384-L387)
  moves the robot by the *commanded* chassis speeds, so simulated wheels point
  the right way instantly.

**How.** Give steering its own constants (for example
`ModuleConstants.kSteerMaxAngularSpeedRadPerSec`), set from what the steering
motor can actually do. Or drop the profile: use a `PIDController` with
continuous input plus kS. Then re-tune `kTurnP`.

---

### 3. Record every match

**What it is.** We save everything the robot sees and does during each match
to a log file, then open it in AdvantageScope afterwards.

**Why top teams do it.** When something goes wrong in a match, you can't
reproduce it in the shop. The log is the only evidence. 2910 and 6328 log
every input and output of every match. 2910 also writes CTRE's own signal log
and CAN bus health ([2910 `Robot.java`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/Robot.java#L167-L172)).

**What we have.** `DataLogManager.start()` only runs inside
`startDataloger()`, and that call is commented out
([robot.py:48](../robot.py#L48), [robot.py:153](../robot.py#L153)). We record
nothing.

**How.** Always call it, first thing in `robotInit`. `DataLogManager` also
records every NetworkTables change by default, so all of our SmartDashboard
telemetry lands in the log for free.

```python
wpilib.DataLogManager.start()
wpilib.DriverStation.startDataLog(wpilib.DataLogManager.getLog())
```

The next step is log *replay* (item 17).

---

### 4. Give PathPlanner the real robot, and use all of the feedforward

**What it is.** `RobotConfig.fromGUISettings()` reads
`deploy/pathplanner/settings.json`. PathPlanner uses the mass, moment of
inertia (MOI) and motor type in that file to work out how fast the robot can
accelerate, and to compute a feedforward for each module along the path.

**Why it matters.**

- A wrong model gives paths the robot can't follow, or paths slower than it
  could go.
- We also discard two things we already have:
  - PathPlanner's per-module feedforwards.
  - The kA (acceleration) term we measured with SysId.

**What we have.**

- [settings.json:18](../deploy/pathplanner/settings.json#L18) says
  `"driveMotorType": "NEO"`, but our drive motors are NEO Vortex.
- [settings.json:12](../deploy/pathplanner/settings.json#L12) says
  `"robotMass": 28.0` kg. From general knowledge (check the 2027 game
  manual), recent FRC robots are about 52 kg before battery and bumpers. The
  MOI value at line 13 also looks like a guess.
- PathPlanner's feedforwards are thrown away (`_feedforwards`):
  [swerve_drive.py:149](../subsystems/swerve_drive.py#L149).
- The drive feedforward only gets a velocity
  ([swerve_module.py:352](../subsystems/swerve_module.py#L352)). That
  overload assumes zero acceleration, so `kDriveA = 0.456`
  ([constants.py:197](../constants.py#L197)) is never used.

**How.**

- Fix `settings.json` in the PathPlanner GUI: Vortex, real weighed mass, an
  MOI estimate from CAD.
- Use the two-argument feedforward overload, which includes kA. It exists in
  our installed wpimath.

```python
# previous setpoint -> new setpoint; kA * (change in speed / 0.02 s) is included
ff_volts = self._drive_feedforward.calculate(self._last_target_speed, target.speed)
self._last_target_speed = target.speed
```

PathPlanner's `DriveFeedforwards` has `accelerationsMPS`, `forcesNewtons` and
`torqueCurrentsAmps`, one entry per module. Pass `accelerationsMPS[i]` into
module `i`'s feedforward during autos.

---

### 5. Trust vision by distance and tag count

**What it is.** When we add a vision measurement to the pose estimator, we
also say how much to trust it. That trust is a *standard deviation*: a bigger
number means less trust.

**Why top teams do it.** AprilTag error grows quickly with distance and
shrinks with more tags in view. Constant trust either over-trusts bad frames
(pose jumps) or under-trusts good ones (slow correction).

**What 6328 does.**
([`Vision.java`, lines 238–261](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java#L238-L261))

- `xyStdDev = coefficient × avgDistance² / tagCount² × cameraFactor`
- It rejects poses outside the field
  ([line 217](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java#L217)).
- It checks single-tag ambiguity
  ([line 193](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/vision/Vision.java#L193)).
- WPILib's docs give the same advice: scale vision x/y trust by distance.

**What we have.**

- A fixed `(0.7, 0.7, huge)` trust:
  [constants.py:235](../constants.py#L235).
- Our `Limelight` class already reads `tag_count` and `avg_tag_distance`, but
  only shows them on the dashboard.
- Our only rejection rule is the spin-rate check.

**How (sketch).**

```python
xy = VisionConstants.kXYStdDevCoefficient * estimate.avg_tag_distance**2 / estimate.tag_count**2
self._pose_estimator.addVisionMeasurement(
    estimate.pose, estimate.timestamp_seconds, (xy, xy, 9999999.0)
)
```

Pick the coefficient so a typical good frame gives about today's 0.7 m, then
tune from logs. Add a rejection for poses outside the field. On our custom
`.fmap`, "the field" is the practice space it describes.

---

### 6. Limit acceleration (and prevent tipping)

**What it is.** We cap how fast the commanded chassis speed may change each
loop, instead of passing joystick values straight to the modules.

**Why top teams do it.**

- Asking for more acceleration than the tires can give makes the wheels slip.
  Slipping wheels wreck odometry and wear tread.
- A raised arm moves the center of mass up, so hard stops can tip the robot.
- Current spikes cause brownouts.

**Evidence.**

- 254 and 3476 use 254's `SwerveSetpointGenerator`, which limits acceleration
  per module using the robot's physics
  ([254 copy](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/lib/pathplanner/util/swerve/SwerveSetpointGenerator.java)).
- 3476 adds an anti-tip layer that lowers the limits based on where its
  mechanisms currently are
  ([`DriveStability.java`](https://github.com/frc3476/FRC-2026-Public/blob/HEAD/Godzilla-Systemcore/src/main/java/first/robot/subsystems/drive/stability/DriveStability.java)).

**What we have.** Slew-rate constants are defined
([constants.py:51-53](../constants.py#L51-L53)) but nothing uses them.

**How.** Our installed PathPlannerLib already includes the generator
(`pathplannerlib/util/swerve.py`). It depends on a correct `RobotConfig`, so
do item 4 first.

```python
from pathplannerlib.util.swerve import SwerveSetpointGenerator, SwerveSetpoint

self._setpoint_gen = SwerveSetpointGenerator(self._robot_config, max_steer_velocity_rads_per_sec)
# each loop, robot-relative:
self._setpoint = self._setpoint_gen.generateSetpoint(self._setpoint, desired_speeds, 0.02)
for module, state in zip(self._modules, self._setpoint.module_states):
    module.setDesiredState(state)
```

A simpler first step: three `wpimath.filter.SlewRateLimiter`s on the joystick
x, y and rotation, using the constants we already have.

---

### 7. Discretize chassis speeds

**What it is.** The robot holds each command for 20 ms. If it drives
straight *and* rotates during those 20 ms, "straight in the robot's frame"
bends into an arc. `ChassisSpeeds.discretize` adjusts the command so the
robot actually ends up where we asked.

**Why top teams do it.** Without it, the robot drifts sideways whenever it
translates and spins at the same time. This shows up badly in autos.

**Evidence.** 6328 calls it first thing in `runVelocity`
([`Drive.java:168`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L168)).

**What we have.** `driveRobotRelative()` doesn't call it
([swerve_drive.py:432](../subsystems/swerve_drive.py#L432)).

**How.** Add one line at the top of `driveRobotRelative`:

```python
chassis_speeds = ChassisSpeeds.discretize(chassis_speeds, 0.02)
```

---

### 8. Small fix: TurtleMode

[commands/turtlemode.py:13](../commands/turtlemode.py#L13) reads
`DriveConstants.kMaxSpeedMetersPerSecondStorage`, which doesn't exist, so the
command crashes if anyone binds it. It also rewrites a shared constant at
runtime. Top teams pass a speed multiplier into the drive command instead
(6328's `DriveCommands.joystickDrive` takes suppliers).

---

## Part B — Drivetrain and control practices

### 9. Run control loops on the motor controller

**What it is.** We compute PID plus feedforward on the roboRIO every 20 ms
and send a voltage. Top teams send a *setpoint* to the motor controller,
which runs the loop on its own processor. That's much faster, and there's no
CAN delay between measuring and acting.

**Why top teams do it.**

- Faster, smoother control.
- Less work for the main loop, which matters more in Python.
- All five teams do this (they use TalonFX motors).

**What we have.** Both swerve loops and the arm loops run on the roboRIO
([swerve_module.py](../subsystems/swerve_module.py),
[arm.py](../subsystems/arm.py)). Steering can't use the Spark MAX loop
directly because the CANcoder is on CAN, not the Spark's data port.

**How, with our hardware.**

1. At boot, read the CANcoder angle.
2. Write that angle into the NEO 550's built-in encoder.
3. From then on, run the Spark MAX's own position loop with position
   wrapping.

YAGSL and Team 2530's coding guidelines describe this approach. Every API
below exists in our installed REVLib.

```python
turn_config.encoder.positionConversionFactor(2 * math.pi / DriveConstants.kTurnGearRatio)
turn_config.closedLoop.setFeedbackSensor(rev.FeedbackSensor.kPrimaryEncoder)
turn_config.closedLoop.pid(p, 0.0, d)
turn_config.closedLoop.positionWrappingEnabled(True)
turn_config.closedLoop.positionWrappingInputRange(-math.pi, math.pi)
# boot: seed from the CANcoder (wheel angle, offset applied)
self._turn_motor.getEncoder().setPosition(absolute_wheel_angle_rad)
# each loop:
self._turn_motor.getClosedLoopController().setSetpoint(
    target.angle.radians(), rev.SparkLowLevel.ControlType.kPosition
)
```

The drive velocity loop can move onboard the same way. `setSetpoint(...,
kVelocity, arbFeedforward=ff_volts)` keeps our SysId feedforward.

**Trade-offs.**

- Onboard gains use different units, so re-tune them.
- Loop internals are harder to log.
- This is exactly the "who owns the control loop" question in
  [hardware-abstraction.md §3.2](hardware-abstraction.md). Decide it per
  mechanism, on purpose.

**Related: velocity filtering.** REV documents a default 32 ms measurement
window with 8-sample averaging for a NEO's built-in (hall) encoder velocity.
That delay limits how high drive kP can go before oscillating. Our installed
REVLib exposes `encoder.uvwMeasurementPeriod` and `encoder.uvwAverageDepth`.
We haven't checked whether these apply to a Vortex on a Spark MAX, so test
before relying on them.

---

### 10. Tune CAN status frames and batch sensor reads

**What it is.** Each motor controller broadcasts its data over CAN at set
rates.

- Signals we read every loop should arrive fast.
- Signals we never read should arrive rarely.

**Why top teams do it.** A crowded CAN bus delays everything on it. Fresh
data matters most for control and odometry.

**Evidence.**

- 2910 refreshes all CTRE signals in one batch
  ([`StatusSignalRefresher.java`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/util/StatusSignalRefresher.java)).
- 254 logs bus health
  ([`CANBusStatusLogger.java`](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/lib/util/CANBusStatusLogger.java)).
- 2910 logs CAN utilization and error counts.

**What we have.**

- Default Spark MAX frame rates.
- Each module refreshes its CANcoder signals separately, with one extra
  `refresh()` call
  ([swerve_module.py:161-185](../subsystems/swerve_module.py#L161-L185)).

**How.**

- Spark MAX: `config.signals.primaryEncoderPositionPeriodMs(...)`,
  `primaryEncoderVelocityPeriodMs(...)`, and so on. All exist in our REVLib.
  Speed up what we read; slow down what we don't.
- CANcoders: one `BaseStatusSignal.refresh_all(...)` call for all four
  modules' signals together.
- Log `wpilib.RobotController.getCANStatus()` so we can see bus utilization.

---

### 11. Current limits from wheel slip, and brownout handling

**What it is.**

- **Slip current** is the drive motor current at which the wheels lose
  traction. Above it, extra current only burns tread and battery.
- **Brownout handling** means lowering current limits when battery voltage
  sags, instead of letting the roboRIO cut power.

**Why top teams do it.** Our robot will have 4 drive motors, 3 + 3 arm
motors, a grabber and steering motors on one battery. Limits keep the robot
in control when the battery is tired.

**Evidence.** 6328's `CurrentLimits.java`:
([link](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/energy/CurrentLimits.java))

- drive 35 A in teleop, 50 A in auto
- turn 15 A
- a 5 A floor and a brownout "probe" rate, so the limits drop when voltage
  sags

**What we have.** A flat 50 A drive and 20 A turn limit
([constants.py:209](../constants.py#L209)), shared by the arm motors
([arm.py](../subsystems/arm.py) uses `kDriveCurrentLimit`).

**How.**

1. Measure slip current. From general knowledge, a common method is to push
   the robot against a wall, ramp drive current slowly, and note the current
   when the wheel speed jumps.
2. Set the drive limit just under that number.
3. Give the arm its own constant.
4. Later, lower limits when `wpilib.RobotController.getBatteryVoltage()`
   sags.

---

### 12. Heading hold

**What it is.** When the driver lets go of the rotation stick, the robot
saves its current heading and uses a PID loop to hold it.

**Why top teams do it.** Without it, carpet, uneven modules and bumps from
other robots slowly turn the robot, and the driver keeps correcting.

**What 254 does.**
([`DriveMaintainingHeadingCommand.java`](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/frc2025/commands/DriveMaintainingHeadingCommand.java#L85-L107))

- It saves the heading only after the stick has been untouched for 0.25 s
  **or** the robot is spinning slower than 10°/s.
- It can also snap to the nearest scoring angle.

**What we have.** Nothing. Zero rotation input means zero rotation command
([commands/swerve_drive.py](../commands/swerve_drive.py)).

**How (sketch).**

```python
if rot != 0.0:
    self._held = None
    omega = rot * DriveConstants.kMaxAngularSpeed
else:
    if self._held is None:            # add 254's settle check here
        self._held = self._swerve.getHeading()   # field heading, item 1
    omega = self._heading_pid.calculate(
        self._swerve.getHeading().radians(), self._held.radians()
    )   # PIDController with enableContinuousInput(-pi, pi)
```

---

### 13. Faster, profiled drive-to-pose

**What it is.** "Drive to this exact spot" for scoring or pickup, done with a
motion profile and feedforward instead of a plain P controller.

**Why top teams do it.** Fast, precise alignment is a big part of cycle time
in most games. Every team studied has one:

- 254: `AutoAlignToPoseCommand` and `PathfindingAutoAlignCommand`
- 6328: [`DriveToPose`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/commands/DriveToPose.java).
  It runs a trapezoid profile on the distance to the target, adds velocity
  feedforward that fades out within 1–5 cm of the goal, and profiles heading
  too.
- 1678: `PIDToPoseCommand`
- 3476: `DriveToPosePIDCommand`

**What we have.** `AlignToPose`
([commands/align_to_pose.py](../commands/align_to_pose.py)) is a good start
but limited:

- P-only on x, y and heading
- capped at `kMaxSpeedMetersPerSecond / 7` ≈ 0.29 m/s
- gives up after 2 s

**How.**

- Run a `TrapezoidProfile` on the straight-line distance to the target.
- Use the profile's velocity as feedforward along the direction to the
  target.
- Add P on the leftover error.
- Use a `ProfiledPIDController` for heading.
- Use the field heading from item 1.

---

### 14. Measure the real wheel radius

**What it is.** Spin the robot slowly in place. The gyro tells us how far it
really turned, and the wheels tell us how far they *think* they rolled.
Compare the two to get the true wheel radius.

**Why top teams do it.** Tread wears down and compresses. A nominal 4" wheel
is not exactly 4". Odometry distance error is directly proportional to the
radius error.

**Evidence.** 6328's `wheelRadiusCharacterization`
([`DriveCommands.java:423`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/commands/DriveCommands.java#L423)):

- It ramps up to 0.25 rad/s.
- `wheelRadius = gyroDelta × driveBaseRadius / averageWheelDeltaRadians`
- `driveBaseRadius` is the distance from robot center to a module. For our
  module positions that is √(0.28575² + 0.28575²) ≈ 0.404 m.

**What we have.** The nominal 4.0"
([constants.py:24](../constants.py#L24)). Re-measure every few events as
tread wears.

---

### 15. Realistic drivetrain simulation

**What it is.** The simulated robot should respond like the real one:
motors take time to speed up, steering takes time to turn, and wheels can
slip.

**Why top teams do it.** Then they can tune and test autos before the robot
exists, and the sim catches problems like item 2.

**Evidence.** 254, 2910 and 3476 all use maple-sim, a Java physics engine
with collisions and tire friction ([2910
`MapleSimSwerveDrivetrain`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/utils/simulation/MapleSimSwerveDrivetrain.java)).
We found no Python port.

**What we have.** The arm sim is a real dynamics model, which is good. The
drivetrain sim moves the robot exactly as commanded, with no motor model
([physics.py:384-387](../physics.py#L384-L387)).

**How.** Model each drive and steering motor with
`wpilib.simulation.DCMotorSim`, fed by the voltage our code applies. Build
the motor models from our own SysId numbers:
`LinearSystemId.identifyVelocitySystemMeters(kV, kA)` for drive and
`identifyPositionSystemRadians(kV, kA)` for steering. Then turn the simulated
module states into chassis motion with kinematics.

---

### 16. High-frequency odometry (later)

**What it is.** Read wheel and gyro positions faster than 50 Hz on a separate
thread, with timestamps, and feed every sample to the pose estimator.

**Why top teams do it.** In 6328's testing, 250 Hz odometry cut the spread of
odometry error from 0.180 m to 0.028 m. The mean error improved less, from
0.388 m to 0.297 m.
([AdvantageKit docs](https://docs.advantagekit.org/theory/high-frequency-odometry))

**Our situation.** Python threads on a roboRIO are expensive. Revisit this on
SystemCore, which has a faster processor.

---

## Part C — Software architecture and tooling

### 17. Log replay and IO layers

**What it is.**

- An **IO layer** puts each mechanism's hardware behind an interface. One
  object holds all its *inputs*: sensor readings. Separate calls send its
  *outputs*: motor commands.
- With that split, the logger can record every input during a match.
- Later, in sim, it can **replay** those inputs into new code. You can
  re-run a real match against a bug fix and see what would have happened.

**Why top teams do it.** The payoff isn't swapping hardware. It's:

- simulation and replay from the same code
- debugging matches you can't reproduce
- tuning against real data

**Evidence.**

- All five teams use IO layers: 254 `DriveIO`/`DriveIOSim`, 2910
  `SwerveIO`/`SwerveIOSim`, 6328
  [`ModuleIO`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/ModuleIO.java),
  1678 `MotorIO`, and 3476.
- 2910 and 6328 use AdvantageKit for replay.

**How this fits our [decision record](hardware-abstraction.md).**

- 254, 2910 and 1678 do wrap individual motors (`MotorIO`). But all three
  are all-TalonFX teams, so they never face the mixed-vendor "who owns the
  loop" problem in §3.2 of our record.
- 6328's `ModuleIO` is one interface per mechanism, which is our Option C.
- So the top teams agree with our record. Its §8 trigger, "replay-based
  debugging becomes a goal", is the one these teams act on.

**How in Python.** PyKit (`robotpy-pykit`, by Team 1757) is a deterministic
logging and replay framework for Python, listed in AdvantageKit's docs. Its
API includes `Logger.recordOutput(key, value)`, `Logger.processInputs(prefix,
inputs)` and a WPILOG writer that AdvantageScope reads.

Start with item 3 (plain logging). Adopt PyKit as its own project, mechanism
by mechanism, starting with the drivetrain.

---

### 18. One `RobotState` with pose history

**What it is.** One object owns "where the robot is and what it's doing", and
keeps a timestamped history, so code can ask "where was the robot at time
*t*?"

**Why top teams do it.**

- A camera frame or a game piece release happened in the past. Aiming and
  vision corrections need the pose *at that moment*.
- Commands read state from one place instead of reaching into subsystems.

**Evidence.**

- 254 [`RobotState.java`](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/frc2025/RobotState.java)
  with a `ConcurrentTimeInterpolatableBuffer`.
- `RobotState.java` in 2910, 6328 and 3476.
- 1678's `MotionCompensatedShootingPlanner` uses robot motion history to
  shoot while moving.

**What we have.** The pose lives inside `SwerveDrive`. WPILib's estimator
keeps its own history for vision, but nothing else can query it.

**How.** `wpimath.interpolation.TimeInterpolatablePose2dBuffer` exists in our
wpimath. Add a sample every loop, then call `sample(timestamp)` when needed.

---

### 19. Superstructure state machine

**What it is.** One coordinator decides which mechanism moves are allowed and
in what order. For example: "retract the elbow before swinging the shoulder
past the bumper", or "no fast driving with the arm fully extended". Commands
ask the coordinator for a goal state instead of moving each mechanism
directly.

**Why top teams do it.** Once there are two or more mechanisms, separate
commands collide physically or fight over requirements.

**Evidence.**

- 254 [`SuperstructureStateMachine.java`](https://github.com/Team254/FRC-2025-Public/blob/HEAD/src/main/java/com/team254/frc2025/subsystems/superstructure/SuperstructureStateMachine.java)
- 2910 [`SuperStructure.java`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/subsystems/SuperStructure.java)
- 3476 has the same pattern.
- WPILib 2027 adds a declarative state machine API to Commands v3 (Java
  first).

**What we have.** Individual commands set arm goals
([arm.py](../subsystems/arm.py)). That's fine with one mechanism. It will
stop being fine as we add more.

**How.**

- An `Enum` of robot states.
- A table of allowed transitions, each one listing the ordered joint moves.
- A coordinator that walks the table.

---

### 20. Tunable numbers behind a tuning-mode switch

**What it is.** A reusable "tunable number" helper.

- In tuning mode it reads its value from the dashboard and logs it.
- Otherwise it returns the value from `constants.py`.

**Why top teams do it.** We keep the live-tuning workflow, but a stray
dashboard edit can't change the robot during a match.

**Evidence.** `LoggedTunableNumber` in
[6328](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/util/LoggedTunableNumber.java),
[2910](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/util/LoggedTunableNumber.java)
and 3476.

**What we have.** Tuning is built separately into each command
([commands/tune_pid.py](../commands/tune_pid.py),
[commands/tune_path_pid.py](../commands/tune_path_pid.py)), with nothing
turning it off at competition.

**How.**

- Write one small helper class, plus a global `TUNING_MODE` constant.
- Use the same switch to keep
  [`DebugConsole`](../debug_console.py) (created unconditionally at
  [robot.py:87](../robot.py#L87)) off a competition robot. For example, skip
  it when `wpilib.DriverStation.isFMSAttached()`.
- In 2027, use WPILib's new Tunables API instead.

---

### 21. Robot identity (practice vs. competition robot)

**What it is.** The code detects which physical robot it is running on and
loads that robot's constants: encoder offsets, CAN IDs and so on.

**Why top teams do it.** A practice robot and a competition robot are never
identical. Without this, someone edits constants before every deploy, and
eventually deploys the wrong ones.

**Evidence.**

- 2910 [`RobotIdentity.java`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/config/RobotIdentity.java)
  picks by controller serial number, with a separate value for simulation.
- 254 keeps `CompTunerConstants` and `PracTunerConstants`.
- 1678 keeps `CompConstants`.

**What we have.** One constants file. Our decision record says to use
branches for different hardware. Its §8 trigger, "two hardware sets must run
at the same time", is exactly when this is needed.

**How.** Map `wpilib.RobotController.getSerialNumber()` to a robot name, and
choose per-robot values (such as `kAngularOffsets`,
[constants.py:188](../constants.py#L188)) from it.

---

### 22. Hardware alerts

**What it is.** WPILib `Alert`s show a clear error or warning on the
dashboard when hardware fails: a disconnected gyro, a dead camera, a CANcoder
with a bad magnet. Elastic has an alerts widget.

**Why top teams do it.** The drive team should know about a dead sensor
*before* the match, not from the replay.

**Evidence.**

- 6328 raises a gyro-disconnected alert, falls back to wheel-based heading
  ([`Drive.java:40`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/subsystems/drive/Drive.java#L40)),
  and raises per-camera disconnect alerts.
- 254 has a `CurrentSpikeDetector` and a CAN bus logger.

**What we have.** Numbers and booleans on SmartDashboard ("CANcoder
Connected", fault bits) that someone has to notice.

**How.**

```python
self._gyro_alert = wpilib.Alert("NavX disconnected", wpilib.Alert.AlertType.kError)
# periodic:
self._gyro_alert.set(not self._gyro.isConnected())
```

---

### 23. Loop timing

**What it is.** Record how many milliseconds each part of the loop takes
(scheduler, swerve periodic, vision, telemetry) every loop.

**Why top teams do it.** A loop that overruns 20 ms makes control and
odometry worse, and it's hard to find without numbers. This matters more in
Python.

**Evidence.**

- `LoggedTracer` in
  [6328](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/util/LoggedTracer.java)
  and 1678.
- 2910 raises the command scheduler's overrun timeout on purpose
  ([`Robot.java:107-108`](https://github.com/FRCTeam2910/2026CompetitionRobot-Public/blob/HEAD/src/main/java/org/frc2910/robot/Robot.java#L107-L108)).

**What we have.** We already hit overruns once and fixed them by moving
telemetry to slower loops (commit `b5f5c8d`). There is no ongoing
measurement.

**How.**

```python
t0 = wpilib.Timer.getFPGATimestamp()
commands2.CommandScheduler.getInstance().run()
wpilib.SmartDashboard.putNumber("Timing/SchedulerMS", (wpilib.Timer.getFPGATimestamp() - t0) * 1000)
```

---

### 24. Battery and energy logging

**What it is.**

- Log current, power and energy used per subsystem.
- Track each battery: which one is in the robot, its health, and how many
  matches it has run.

**Why top teams do it.** Weak batteries cause brownouts and odd behavior that
looks like a code bug.

**Evidence.**

- 6328 [`BatteryLogger`](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/HEAD/src/main/java/org/littletonrobotics/frc2026/energy/BatteryLogger.java)
  (current, power and energy per subsystem).
- 1678 `BatteryCheckerIO` (shows results on Elastic and the robot's lights).
- 3476 `BatteryLogger`.

**What we have.** Battery voltage on the dashboard only.

**How.** Sum each motor's `getOutputCurrent()` per subsystem and log it.
Process side (general knowledge): number every battery, test them with a
battery analyzer, and keep a log of which battery ran which match.

---

### 25. Run tests automatically (CI)

**What it is.** GitHub Actions runs `python -m robotpy test` on every push.

**Why teams do it.** A broken change is caught at push time, not in the pit.

**Evidence.**

- 2910 and 1678 have build workflows.
- Most top-team repos have very few unit tests. 254's 2025 repo and 2910's
  2026 repo have zero test files. They lean on sim and logs instead.

**What we have.** 51 tests (a real strength) and no `.github/workflows/`, so
the tests only run when someone remembers.

---

## Part D — 2027: SystemCore will break our code

[AGENTS.md](../AGENTS.md) says we target 2027 "with the roboRIO platform in
mind". FIRST's draft 2027 rules make **SystemCore the only legal robot
controller** in 2027
([rule preview](https://community.firstinspires.org/2026-event-robot-rule-preview-for-2027-season-part-1)).
WPILib 2027 is still in alpha, so details may change
([changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)).

| 2027 change | What breaks for us | What to do |
|---|---|---|
| SPI removed from SystemCore | NavX on `kMXP_SPI` ([swerve_drive.py:70](../subsystems/swerve_drive.py#L70)) won't connect | Use SystemCore's built-in IMU (sim support exists) or a CAN gyro |
| Python names become snake_case (alpha 6); constants ALL_CAPS (alpha 7) | Nearly every WPILib call in every file | Plan one migration pass; keep our own names consistent |
| SmartDashboard / SendableChooser replaced by Telemetry and Tunables (alpha 7) | All telemetry and every tuning command | Route telemetry through one module now, so the swap happens in one place |
| `robotInit` removed; use the constructor (alpha 5) | [robot.py:25](../robot.py#L25) | Small change |
| Multiple CAN buses | Nothing breaks | Put the drivetrain on its own bus |
| Commands v3 and OpMode framework (Java first) | Nothing yet | Watch for RobotPy support |
| Talon and VictorSP illegal; a motor limit is coming | Nothing (we use Spark MAX) | Count motors against the limit at kickoff |

What top teams are doing: 3476's public repo already has SystemCore versions
of its 2026 robot, and the team has a separate
[`2027-Migrator`](https://github.com/frc3476/2027-Migrator) repo.

Our [notes.txt](notes.txt) mentions a field-coordinate origin change. We
could not confirm that in the WPILib changelog. Limelight's docs do describe
a centered-origin option for maps. Treat it as unverified until kickoff.

---

## Part E — Strategy and team process

This part is general knowledge plus the sources linked.

### 26. Strategic design before CAD

List every way to score. Estimate points per second of match time for each
one, then rank them into a **priority list** and cut from the bottom.
Karthik Kanagasabapathy's *Effective FIRST Strategies* is the standard talk
on this ([PDF](https://www.firstinspires.org/hubfs/web/program/frc/resources/effective-strategies.pdf?hsLang=en)).
The usual lesson: a robot that does fewer things reliably beats a robot that
does everything badly.

### 27. Finish early; drive practice is a feature

Top teams treat driver practice hours as part of the robot. That means the
robot (or a practice robot) must work weeks before the first event, not the
night before. More complex robots need more practice, not less.

### 28. Scout with data

- **Before an event:** Statbotics' EPA estimates each team's average point
  contribution, so you can scout teams before you see them play
  ([Statbotics](https://github.com/avgupta456/statbotics)).
- **At the event:** match scouting feeds the pick list. 1678 publishes its
  whole stack:
  [picklist editor](https://github.com/frc1678/picklist-editor-2026-public),
  [server](https://github.com/frc1678/server2-2026-public),
  [stand scouting app](https://github.com/frc1678/stand-strategist-2026-public).

### 29. Learn from the top teams during the season

Many top teams post build threads during the season (Chief Delphi's Open
Alliance) and publish their code after it. Reading the five repos in this
document is the fastest way to see what "good" looks like each year.

---

## What we already do well

- Feedforward measured with SysId, recorded in
  [sysid-results.md](sysid-results.md).
- A two-joint gravity feedforward on the arm, with the control loop in
  `periodic()` so no command can freeze it.
- A real dynamics model for the arm in `physics.py`.
- Vision frames de-duplicated by timestamp, plus a spin-rate rejection.
- Telemetry already moved to slower loops to protect the 20 ms loop.
- 51 automated tests, more than most of the top-team repos studied.

---

## Glossary

- **Feedforward (kS, kV, kA, kG):** voltage predicted from physics before any
  error exists.
  - kS: overcome friction
  - kV: hold a speed
  - kA: accelerate
  - kG: hold against gravity
- **Feedback (PID):** voltage that corrects the error that remains after
  feedforward.
- **Motion profile:** a speed-limited path from the current position to the
  goal, so the mechanism doesn't jump.
- **Odometry:** estimating position from wheel and gyro movement alone.
- **Pose estimator:** combines odometry with vision, weighting each by trust.
- **Standard deviation (vision trust):** how much a measurement might be off.
  Bigger means trusted less.
- **Discretize:** correcting a command for the fact that it's held for 20 ms
  while the robot rotates.
- **IO layer:** a mechanism's hardware access behind an interface, with
  inputs grouped so they can be logged and replayed.
- **Log replay:** re-running robot code in sim using the inputs recorded
  during a real match.
- **Slip current:** drive current above which the wheels lose traction.
- **Brownout:** battery voltage dips low enough that the controller cuts motor
  power to protect itself.
- **CAN status frame:** a periodic message a device sends with its data.
  Faster frames mean fresher data and more bus traffic.

---

## Sources

**Top-team repositories**
- [Team254/FRC-2025-Public](https://github.com/Team254/FRC-2025-Public)
- [FRCTeam2910/2026CompetitionRobot-Public](https://github.com/FRCTeam2910/2026CompetitionRobot-Public)
- [Mechanical-Advantage/RobotCode2026Public](https://github.com/Mechanical-Advantage/RobotCode2026Public)
- [frc1678/C2026-Public](https://github.com/frc1678/C2026-Public)
- [frc3476/FRC-2026-Public](https://github.com/frc3476/FRC-2026-Public)

**Results**
- [2026 Championship playoffs](https://frc-events.firstinspires.org/2026/CMPTX/playoffs)
- [2025 Championship results](https://www.firstinspires.org/community-blog/2025-thank-you-for-an-outstanding-first-championship)

**Docs**
- [Limelight MegaTag2](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-robot-localization-megatag2)
- [WPILib pose estimators](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose-estimators.html)
- [AdvantageKit high-frequency odometry](https://docs.advantagekit.org/theory/high-frequency-odometry)
- [PyKit](https://pypi.org/project/robotpy-pykit/) ([API docs](https://pykit.readthedocs.io/en/latest/pykit.html))
- [maple-sim](https://shenzhen-robotics-alliance.github.io/maple-sim/)
- [REV SPARK MAX parameters](https://docs.revrobotics.com/brushless/spark-max/parameters)
- [Team 2530 coding guidelines](https://team2530.github.io/Documentation/programming/RobotCodingGuideLines)

**2027**
- [WPILib "New for 2027"](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
- [FIRST 2027 rule preview, part 1](https://community.firstinspires.org/2026-event-robot-rule-preview-for-2027-season-part-1)

**Strategy**
- [Effective FIRST Strategies](https://www.firstinspires.org/hubfs/web/program/frc/resources/effective-strategies.pdf?hsLang=en)
- [Statbotics](https://github.com/avgupta456/statbotics)
