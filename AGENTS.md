# AGENTS.md

Working notes for Team 8326's `try-robotpy` project.

## What this repo is

This is a command-based RobotPy 2026 testbed targeting the 2027 FRC season on a roboRIO. It drives an MK4i L2 swerve chassis and a two-stage arm with a grabber.

Hardware and software stack:

- Team 8326, set in `.wpilib/wpilib_preferences.json`.
- RobotPy 2026.2.2 on Python 3.14. Activate `.venv\Scripts\activate` before running commands.
- Vendor libraries in `pyproject.toml`: `robotpy-rev==2026.0.4`, `phoenix6==26.3.0`, `robotpy-navx==2026.0.1.1`, `robotpy-pathplannerlib==2026.1.2`.
- Swerve: four MK4i modules using Spark MAX controllers, NEO Vortex drive motors, NEO 550 azimuth motors, CTRE CANcoders, and a NavX gyro on MXP SPI.
- Vision: three Limelight cameras publishing MegaTag2 poses over NetworkTables.
- Arm: two stages of three NEO Vortex motors on 1/60 gearboxes, tracked by the lead Spark MAX relative encoder in each stage, plus a single Spark MAX grabber.

## Commands

Run everything through `python -m robotpy`. Do not call `python robot.py sim` or `wpilib.run(Robot)`, both are deprecated in RobotPy 2026.

| Task | Command |
|------|---------|
| Sync roboRIO cache | `python -m robotpy sync` |
| Deploy to roboRIO | `python -m robotpy deploy` |
| Run GUI sim | `python -m robotpy sim` |
| Run headless sim | `python -m robotpy sim --nogui` |
| Run all tests | `python -m robotpy test` |
| Filter tests | `python -m robotpy test -k <pattern>` |

## Layout

```
try-robotpy/
├── commands/
│   ├── align_to_pose.py     # Field-relative pose alignment PID
│   ├── arm_auto.py          # Registers named commands and loads the auto
│   ├── module_test.py       # Single-module dashboard test
│   ├── swerve_drive.py      # Default teleop drive command
│   ├── sysid.py             # Steering SysId routines
│   ├── tune_path_pid.py     # Live PathPlanner translation/rotation tuning
│   ├── tune_pid.py          # Live module drive/turn PID and turn FF tuning
│   └── turtlemode.py        # Slow-mode command
├── subsystems/
│   ├── arm.py               # Two-stage arm, grabber, live dashboard tuning
│   ├── limelight.py         # NetworkTables MegaTag2 client
│   ├── swerve_drive.py      # Swerve kinematics, odometry, vision, PathPlanner
│   └── swerve_module.py     # Single MK4i module
├── deploy/pathplanner/      # PathPlanner settings, autos, paths, navgrid
├── docs/                    # Arm control notes, custom .fmap files, SysId data
├── tests/                   # Pure-Python, pyfrc smoke, and sim tests
├── constants.py             # CAN IDs, geometry, gains, vision, auto, OI
├── debug_console.py         # Remote Python eval over NetworkTables, test only
├── physics.py               # pyfrc physics engine, must stay in repo root
├── pyproject.toml           # RobotPy version, components, vendor deps
└── robot.py                 # TimedCommandRobot entry point
```

Keep `physics.py` in the project root. Moving it into a subfolder makes pyfrc fail with `Cannot enable physics support`.

`logs/`, `recordings/`, `ctre_sim/`, `simgui*.json`, `.omo/`, and `opencode.jsonc` are gitignored. Shared dashboard layouts `elastic-layout.json` and `networktables.json` stay tracked.

## How the code fits together

`robot.py` builds `SwerveDrive` and `Arm`, loads the auto via `getArmAuto()`, binds the Xbox controller, and puts tuning commands on SmartDashboard under `Tune/` and `Test/`.

`SwerveDrive` owns `AutoBuilder.configure(...)` inside `__init__`. Every loop in `SwerveDrive.periodic`, it refreshes each CANcoder once, updates `SwerveDrive4PoseEstimator`, fuses any fresh Limelight frames, and updates `Field2d`.

Both swerve control loops run on the roboRIO and send voltage to the Spark MAX controllers. We do not use the Spark MAX onboard closed-loop controllers.

`Arm.periodic` owns the arm control loop. Every tick while enabled, it steps both profiled PIDs, adds two-link gravity feedforward, and writes motor voltages. Commands only call `setGoal`, and `goTo`, `extendArm`, and `retractArm` end on `atGoal`. Keep this loop in `periodic`, not in a default command. A default command would get preempted by any command requiring `Arm`, freezing the arm on stale voltage.

Arm startup assumes the mechanism sits at home, with `theta1 = pi/2` and `theta2 = pi`. `Arm.__init__` seeds the first motor's relative encoder in each stage to those angles and tracks unwrapped continuous radians. `physics.py` starts `_ArmSim` at the same home pose and writes joint positions and velocities straight into those lead encoder sims.

`commands/arm_auto.py` registers PathPlanner named commands before constructing `PathPlannerAuto`. PathPlanner resolves names while parsing the `.auto` file inside `PathPlannerAuto.__init__`, and a missing name only logs a warning, silently dropping steps.

Dashboard telemetry runs slower than control through `addPeriodic`. `SwerveDrive.publishTelemetry`, `Arm.publishTelemetry`, and `Arm.updateDashboardTuning` run at 10 Hz, and `SwerveDrive.publishSlowTelemetry` runs at 1 Hz. Do not put fast control work in those callbacks.

`physics.py` moves the simulated chassis from the last commanded `ChassisSpeeds`, then updates the simulated drive encoders, CANcoders, and NavX yaw so odometry matches the physics pose. It also steps the coupled two-link arm model and mirrors grabber duty into the grabber encoder.

## Code conventions

- Type-annotate function parameters and return values.
- Keep docstrings short. Include units and expected ranges when they matter.
- Comment non-obvious math, coordinate conventions, and hardware quirks. Skip comments that just restate the code.
- Put reference links at the top of complex files.
- Use explicit config objects like `rev.SparkMaxConfig` instead of scattered setters.
- Keep CAN IDs, Limelight names, and hardware measurements in `constants.py`.
- Use SI units internally and include the unit in constant names, such as `kMaxSpeedMetersPerSecond`.
- Copy tuned dashboard gains back into `constants.py`. SmartDashboard edits vanish on restart.

## Testing

Run `python -m robotpy test` before committing. The suite has three kinds of tests:

- Pure-Python math and constant checks that never touch the HAL (`test_constants.py`, `test_arm_control.py`, `test_arm_model.py`).
- pyfrc smoke and wiring checks (`test_basic.py`, `test_sysid.py`).
- Full simulation tests backed by `physics.py` (`test_swerve_sim.py`, `test_arm_sim_wiring.py`, `test_arm_tuning.py`, `test_grabber_sim.py`).

To smoke-test without a window, run `python -m robotpy sim --nogui` for 10 to 20 seconds and check that init completes and the scheduler stays alive.

## Tuning and controls

Current teleop bindings in `robot.py`:

- Left stick translates and right stick X rotates, field-oriented.
- X pathfinds to `AutoConstants.kDriveToOriginPose`, then runs `AlignToPose`.
- Y holds `AlignToPose` toward `AutoConstants.kDriveToOriginPose`.
- A extends the arm when pressed and retracts it when released.

SmartDashboard tuning entries:

- `Tune/Tune Drive PID`, `Tune/Tune Turn PID`, and `Tune/Tune Turn FF` exercise the front-left module with live gains under `PID/Drive`, `PID/Turn`, and `PID/Turn FF`.
- `Tune/Tune Path Translation PID` and `Tune/Tune Path Rotation PID` follow `Tune Translatoin PID.path` and `Tune Rotational PID.path`. Yes, `Translatoin` is misspelled in both the filename and `kTuneTranslationPathName`, so update them together if you fix it.
- Arm goals and gains tune live under `Arm/First Stage Goal (deg)`, `Arm/Second Stage Goal (deg)`, `PID/Arm First Stage`, `PID/Arm Second Stage`, `PID/Arm First Stage FF`, and `PID/Arm Second Stage FF`.
- Steering SysId bindings and `DataLogManager` startup are commented out in `robot.py`. Uncomment `startDataloger()` and `configureSysidKeybinds()` before characterizing steering.
- The active auto is `Arm Auto` in `deploy/pathplanner/autos/`. `RobotConfig.fromGUISettings()` reads `deploy/pathplanner/settings.json`, so keep robot geometry up to date in the PathPlanner GUI.

## API gotchas

### Entry point and packaging

- Never call `wpilib.run(Robot)` in `robot.py`.
- In `pyproject.toml`, `[tool.robotpy]` uses `components`, not `robotpy_extras`.
- Put vendor packages in `[tool.robotpy].requires` as a list of strings, not a key-value table.
- `requirements.txt` is UTF-16 LE freeze output. Edit `pyproject.toml` instead.

### REV Spark MAX

- `rev.ResetMode` and `rev.PersistMode` are top-level classes, not nested under `rev.SparkBase`.
- `wpilib.MotorControllerGroup` lives directly in `wpilib`.
- `DriverStation.say()` does not exist. Use `print()`.
- Motor presets are methods, so include parentheses: `rev.SparkBaseConfig.Presets.REV_Vortex()` and `REV_NEO_550()`.
- Call `setIdleMode(...)`, not `idleMode(...)`.
- Simulate Spark MAX relative encoders with `rev.SparkRelativeEncoderSim`.

### CTRE CANcoder

- CANcoders talk over CAN and cannot plug into a Spark MAX data port. Steering control must run on the roboRIO.
- `get_absolute_position()` wraps every turn. Use `get_position()` for continuous SysId data.
- Batch status signal updates with `BaseStatusSignal.refresh_all(...)` instead of blocking per signal.
- In sim, write `cancoder.sim_state.set_raw_position(...)` and `set_velocity(...)`, then advance a sim tick before reading back.

### NavX

- `getAngle()` is clockwise-positive. `SwerveDrive.getRotation2d()` negates it to match WPILib's CCW-positive convention.
- `zeroYaw()` zeroes heading without wiping odometry translation.
- The sim device is `"navX-Sensor"`, indexed by `gyro.getPort()`, which is `0` for `kMXP_SPI`.

### Limelight MegaTag2

- Read `botpose_orb` for the loaded `.fmap` coordinate frame. Do not use `botpose_orb_wpiblue` with a custom field map.
- Send `robot_orientation_set` every frame. Yaw is CCW-positive with 0 degrees pointing along the `.fmap` +X axis.
- Deduplicate frames by `source_time_us` so each measurement enters the pose estimator once.
- MegaTag2 heading comes from our own gyro, so `kVisionStdDevs` trusts translation and assigns a huge heading standard deviation.
- Reject vision frames when spin rate exceeds `kMaxAngularVelocityDps`.
- Limelight publishes `tv` as a double despite docs calling it an int.
- Camera NT names, IPs, and robot-space mount poses in each camera's web UI must match `VisionConstants.kLimelights`.

### PathPlanner

- `PPHolonomicDriveController` has no public gain setters. Live path tuning touches private `_xController`, `_yController`, and `_rotationController`, so re-check those after library upgrades.
- Path tuning commands disable alliance flipping so runs always start at the blue-origin pose.
- `teleopInit` cancels `self.auto_command` so a running auto cannot bleed into teleop.

### Simulation and unit tests

- Use `from pyfrc.physics.units import units` instead of standalone `pint.Quantity` objects.
- `physics.py` only integrates while enabled. Tests that inject raw sensor values must step while disabled so physics does not overwrite them.
- NavX `getAngle()` and CANcoder status signals only reflect written sim values after a sim tick. CANcoder raw positions are in rotations and include the module's angular offset.
- Do not pass file paths to `python -m robotpy test`, such as `-- tests/test_basic.py`. robotpy spawns isolated workers per robot test and forwards your args, causing workers to collect the whole file and crash with `SparkMax instance already created`. Run `python -m robotpy test` bare or filter with `-k`.

### Debug console

- `debug_console.py` executes arbitrary Python sent to `/Debug/Cmd` and writes output to `/Debug/Out`. `robotInit` starts it unconditionally. Remove or disable it before any competition match.
- NetworkTables drops identical writes, so change the string slightly to run the same snippet twice.
- Everything runs on the main robot loop. Blocking code stalls the robot.

## Known gaps

- PathPlanner translation and rotation PID gains in `AutoConstants` are starting guesses and need real-robot tuning.
- Arm PID, feedforward, and second-stage CAD mass/travel numbers in `ArmConstants` are placeholders waiting on hardware measurements.
- `kMaxSpeedMetersPerSecond = 2.0` is a low testing cap, not the drivetrain's real top speed.
