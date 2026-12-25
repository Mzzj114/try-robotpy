# FRC Technology Survey for 2027

Notes written December 2026, before the 2027 kickoff.

## Where this repo already is

This repo already covers the core modern FRC stack:

- Command-based robot code (`commands2`)
- MK4i swerve drive with kinematics, odometry, and pose estimation
- Limelight MegaTag2 localization over NetworkTables
- PathPlanner paths, named commands, and on-the-fly pathfinding
- PID + feedforward control for swerve and the two-stage arm
- pyfrc physics simulation and tests

The main gaps are not more swerve practice. They are the 2027 platform migration, observability and reliability, mechanism coordination, vision beyond localization, and game-specific automation.

## 1. Most urgent for 2027: SystemCore migration

2027 is the first season where SystemCore replaces the roboRIO as the legal main controller. WPILib 2027 is in beta as of late December 2026 and has unusually large breaking changes. Verify against the final kickoff docs, but plan for:

- **The current NavX on MXP SPI will not carry over.** SystemCore removed SPI and SPI IMUs. Use the SystemCore onboard IMU or a CAN gyro.
- WPILib Java packages move from `edu.wpi.first.*` to `org.wpilib.*`. Python APIs move to `snake_case`.
- **SmartDashboard, SendableChooser, and Sendable are replaced by Telemetry, Tunables, and Selectable.**
- Constants become `ALL_CAPS`; CAN devices take a `CANPort` enum; `ChassisSpeeds` and `SwerveModuleState` are being renamed.
- Field coordinates change in 2027 beta: **origin at field center, +X toward blue**, rotated 180 degrees from previous years. This affects PathPlanner settings, auto poses, Limelight `.fmap` coordinates, and vision constants.
- NetworkTables v3 support is removed; use NT4 / `pyntcore`. AprilTag and CameraServer move to vendordeps.
- New multi-platform FIRST Driver Station; NI Driver Station and roboRIO imaging are gone.
- RobotPy 2027 beta exists. Vendor libraries (CTRE, Choreo, PhotonVision, etc.) were still catching up to WPILib 2027 beta in December 2026.

Suggested pre-kickoff move: create a 2027 migration branch, try importing the project into the 2027 beta or simulation, and list every breakage without rewriting the whole robot yet. Remove the remote Python eval/test hooks before competition.

## 2. Common FRC technologies not yet practiced here

### Reliability and observability

- **Always-on logging and log replay/visualization** — `DataLogManager` plus AdvantageScope became standard around **2024**, with AdvantageKit IO layers popular in **2024-2026**. AdvantageKit and MapleSim are mainly Java, but Python teams can log `.wpilog` and inspect it in AdvantageScope. `startDataloger()` is currently commented out in `robot.py`.
- **Driver dashboard and alerts** — Elastic Dashboard became common around **2025**, along with WPILib Alerts for disconnected devices, brownouts, CAN errors, and other faults.
- **Power and brownout management** — current limits, battery monitoring, energy budgeting, and current-draw strategy. This was a major lesson in **2026 REBUILT**, where shoot-on-the-move robots drew enough current to brown out.
- **Mechanism homing and calibration** — limit switches, absolute encoders with relative-encoder backup, and startup state verification. `Arm` currently assumes it starts at home; many teams add a homing routine or absolute sensor.
- **CAN diagnostics** — status signal frequency tuning, bus utilization, device health, and loop overrun logging.

### Architecture and controls

- **Superstructure / state machines** — coordinating elevator, arm, intake, shooter, and climber with interlocks and setpoint states. Prominent in **2025 Reefscape** and **2026 REBUILT**. `Arm` is currently a standalone periodic controller; a full game robot usually needs a coordinator above subsystems.
- **Full SysId characterization** — quasistatic and dynamic tests for drive, steering, and mechanisms. Steering SysId scaffolding exists; drive and arm characterization are missing.
- **On-controller control vs roboRIO loops** — CTRE Phoenix 6 Motion Magic and Spark MAX onboard closed-loop are common options. This repo deliberately runs control loops on the roboRIO; know the tradeoff exists.
- **Choreo** — time-optimal trajectory generation, widely adopted alongside or instead of PathPlanner around **2024-2025**. Many teams use PathPlanner for pathfinding and flexible autos, and Choreo for fast fixed trajectories.
- **Auto tooling** — modular auto building blocks, alliance-aware autos, auto alignment, dynamic drive-to-nearest-scoring-pose selection, and auto testing in simulation. PathPlanner and pose alignment exist; next concepts are automatic target selection and combining paths with vision alignment per game piece.
- **Tilt/attitude balancing** — a recurring game-specific control problem from **2012 Rebound Rumble** bridges and **2023 Charged Up** Charge Station. Usually the driver gets on the platform and a one-button routine uses gyro pitch/roll to drive past center, reverse, and hold level. Individually simple, but a good example of closed-loop attitude control and game-specific automation that teams implement when the game calls for it.

### Vision beyond localization

- **Game-piece / object detection** — neural-network detection, color and shape detection, and Limelight/PhotonVision detectors. Big in **2024 Crescendo** (notes), **2025 Reefscape** (coral/algae), and **2026 REBUILT** (fuel).
- **Vision aiming and ballistics** — distance-to-RPM lookup tables, hood angle, turret tracking, and **shoot-on-the-move** with time-of-flight and robot velocity compensation. Shoot-on-the-move was the defining new software problem of **2026 REBUILT**.
- **Multi-camera vision** — PhotonVision on Orange Pi 5, global-shutter cameras, exposure/gain tuning, camera placement, and redundancy became mainstream in **2025**.
- **Vision simulation** — simulating AprilTag detections and testing the full filtering/pose pipeline before hardware, common in **2024-2026** technical binders.
- **High-rate odometry and timestamp-aware pose estimation** — 100-250 Hz odometry buffers and latency compensation for moving cameras/turrets, popularized by teams such as 6328 in **2025-2026**.
- **QuestNav** — Meta Quest VR headset SLAM for robot localization, a notable **2025-2026** experiment. Mounting, lighting, battery, and setup reliability are known tradeoffs; many teams pair it with AprilTags or keep camera fallback.

### Sensors and mechanisms

- Beam-break sensors, **LaserCAN**, CANrange, and time-of-flight sensors for game-piece presence and precise alignment (notably **2025**).
- Color sensors, limit switches, and motor current sensing to detect intakes and stalls.
- Flywheels, turrets, hoods, linear elevators, climbers, and hoppers/indexers — mostly velocity control, setpoint gating, and state sequencing.
- CAN topology and multiple CAN buses, especially relevant with SystemCore.

### Driver and strategy features

- Automatic scoring alignment, nearest-target selection, heading snapping, and driver-assist buttons.
- Controller rumble and LED feedback for game state, piece held, and alignment readiness.
- Operator button boxes or macropads, common in **2025** technical binders.
- **FMS match-state awareness** — for example, **2026 REBUILT** active/inactive hub shifts required reading FMS/game data and showing match phase on the dashboard.

## 3. Interesting technology timeline by year

| Year | Notable technology |
|---|---|
| **2019** | WPILib trajectory generation / Ramsete; Limelight-era vision targeting, mostly retroreflective tape then |
| **2020** | WPILib simulation and Romi; PathWeaver trajectory workflows |
| **2022** | Swerve revival with Falcon 500; PathPlanner gaining adoption |
| **2023** | **AprilTags become standard** with WPILib pose estimation; PhotonVision; PathPlanner swerve; fiducial localization goes mainstream |
| **2024** | AdvantageKit/AdvantageScope logging and replay; Choreo; Phoenix 6/Kraken; on-the-fly pathfinding; game-piece object detection; vision simulation |
| **2025** | QuestNav; Limelight 4; Orange Pi + PhotonVision multi-camera; state machines/superstructures; high-rate odometry; LaserCAN; Elastic dashboards |
| **2026** | Shoot-on-the-move and turret ballistic solvers; FMS shift awareness; QuestNav + AprilTag fusion; brownout/power-budget lessons; SystemCore alpha testing |
| **2027** | SystemCore + WPILib 2027 platform transition, new Driver Station, Commands v3/OpMode, Telemetry/Tunables APIs |

## 4. Priorities given limited practice time

1. **2027 migration checklist** — SystemCore IMU instead of NavX, WPILib/RobotPy 2027 package and API changes, field coordinate change, field maps, vendor library status.
2. **Observability** — enable DataLogManager, add AdvantageScope/Elastic, add Alerts, remove debug eval hooks.
3. **Safety and reliability** — startup homing and arm safety assumptions, disconnect handling, brownout/current strategy.
4. **Concept-level learning only** — superstructure/state machines, full SysId, game-piece detection, shooter/turret/shoot-on-the-move math, Choreo vs PathPlanner, QuestNav, and vision simulation. These do not all need implementation before kickoff, but knowing they exist shows where to reach once the 2027 game is revealed.
