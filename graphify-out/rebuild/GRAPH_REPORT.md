# Graph Report - Rebuilt2026  (2026-12-02)

## Corpus Check
- Corpus is ~38,112 words - fits in a single context window. You may not need a graph.

## Summary
- 854 nodes · 1835 edges · 50 communities (23 shown, 27 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 107 edges (avg confidence: 0.85)
- Token cost: AST 0 · semantic extraction usage unavailable

## Graph Freshness
- Built from commit: `0af4c2d4`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- Robot State and Shot Calculation
- Shooter Subsystems and Hardware
- Swerve Commands and Characterization
- Turret Aiming and Bindings
- Climber and Indicator Lights
- Phoenix Device Configuration
- Repository and Build Guidelines
- Vision Camera Interfaces
- Intake Controls
- Robot Lifecycle
- Robot and Mechanism Constants
- Generated Swerve Tuning
- Shooting Command Sequences
- Autonomous Integration Plan
- Vision Pose Estimator
- PhotonVision Simulation
- Drivetrain Telemetry
- Range Calibration and Feeding
- Flywheel Speed Control
- Hopper and Reverse Controls
- PhotonVision Camera Inputs
- Vision Input Contract
- Swerve Setup and Calibration
- Leto Integration Progress
- Vision Estimate Data
- Vision Trial Logging
- Shooter Dashboard Controls
- Controller Rumble
- Field Zones and Hopper Gating
- Competition Integration Plan
- Hopper and Flywheel Sequencing
- Leto Interface Architecture
- Leto Integration Risks
- ShootFuel State Checks
- Phoenix Licensing and CAN
- Hopper Forward Command
- Phoenix Tuner Diagnostics
- Turret Integration Plan
- WPILib License Terms
- Robot Program Entry
- Firmware and Dependency Versions
- Driver Station and Imaging
- Shooter Calibration Integration
- CAN Device Identification
- Generated Build Metadata

## God Nodes (most connected - your core abstractions)
1. `RobotStateMachine` - 83 edges
2. `Phoenix Tuner X: A Beginner's Guide to Configuring an FRC Robot` - 67 edges
3. `Leto_old_notused to leto_main Branch Integration Plan` - 61 edges
4. `Turret` - 45 edges
5. `Flywheel` - 42 edges
6. `RobotContainer` - 34 edges
7. `CommandSwerveDrivetrain` - 33 edges
8. `PhotonVisionIO` - 32 edges
9. `PhotonVisionSimIO` - 30 edges
10. `Hopper` - 26 edges

## Surprising Connections (you probably didn't know these)
- `roboRIO Deploy Directory` --semantically_similar_to--> `Deployable Assets`  [INFERRED] [semantically similar]
  src/main/deploy/example.txt → AGENTS.md
- `CAN ID Collision Audit` --conceptually_related_to--> `CAN Device Map`  [INFERRED]
  plans/leto_merge_plan.md → docs/Phoenix-Tuner-X-Beginner-Guide.md
- `Build and Simulation Verification` --conceptually_related_to--> `gradlew simulateJava`  [INFERRED]
  plans/leto_merge_plan.md → AGENTS.md
- `Leto_old_notused to leto_main Branch Integration Plan` --cites--> `Leto_old_notused Merge Progress Tracker`  [EXTRACTED]
  plans/leto_merge_plan.md → plans/LETO_MERGE_PROGRESS.md
- `Stage Checklist` --references--> `Integration Stage Sequence`  [EXTRACTED]
  plans/LETO_MERGE_PROGRESS.md → plans/leto_merge_plan.md

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Autonomous named command reconciliation** — plans_leto_merge_plan_robotcontainer, plans_leto_merge_plan_pathplanner_namedcommands, plans_leto_merge_plan_named_command_and_auto_audit [EXTRACTED 1.00]

## Communities (50 total, 27 thin omitted)

### Community 0 - "Robot State and Shot Calculation"
Cohesion: 0.05
Nodes (7): RobotStateMachine, RobotState, ACTIVE, INACTIVE, ShotSolution, PoseEstimate, RawFiducial

### Community 1 - "Shooter Subsystems and Hardware"
Cohesion: 0.05
Nodes (4): MotorConstants, TurretConstants, Hood, AlignTest

### Community 3 - "Turret Aiming and Bindings"
Cohesion: 0.07
Nodes (4): AlignTurretToHub, MoveTurret, SetTurretAngle, Turret

### Community 4 - "Climber and Indicator Lights"
Cohesion: 0.09
Nodes (3): ClimbPole, Climber, LedCANdle

### Community 5 - "Phoenix Device Configuration"
Cohesion: 0.08
Nodes (31): Bring-up Checklist, CANcoder, CANcoder Status LEDs, CANdi, CANdle, CANrange, Chief Delphi, Configuration at Startup (+23 more)

### Community 6 - "Repository and Build Guidelines"
Cohesion: 0.09
Nodes (30): AlignTest, Choreo, CTRE TunerConstants, Deployable Assets, Gradle Wrapper, gradlew build, gradlew deploy, gradlew simulateJava (+22 more)

### Community 8 - "Intake Controls"
Cohesion: 0.12
Nodes (4): HomeIntake, RunIntake, IntakeConstants, Intake

### Community 10 - "Robot and Mechanism Constants"
Cohesion: 0.10
Nodes (12): Constants, AutoConstants, ClimberConstants, DriveConstants, GyroConstants, Mode, REAL, SIM (+4 more)

### Community 14 - "Autonomous Integration Plan"
Cohesion: 0.13
Nodes (20): AimPrep, AlignTurretToHub, Branch Comparison Refresh, Bucket A Target-Only Additions, Bucket D Modified on Both Sides, CANdle Lighting, Climber, Generated Javadoc Decision (+12 more)

### Community 23 - "Swerve Setup and Calibration"
Cohesion: 0.15
Nodes (13): CAN bus, CAN Bus Termination, CANcoder Magnet Offset, Pigeon 2.0, Pigeon 2 Mount Calibration, Swerve Encoder Calibration, Swerve Precheck, Swerve Project Generator (+5 more)

### Community 24 - "Leto Integration Progress"
Cohesion: 0.15
Nodes (13): Finalize Integration, Integration Stage Sequence, Real-Robot Bring-Up, Second Pigeon2/CANivore Drivetrain, TunerConstants2, Decision Log, Execution Findings, Leto_old_notused Merge Progress Tracker (+5 more)

### Community 29 - "Field Zones and Hopper Gating"
Cohesion: 0.22
Nodes (6): FieldZone, ALLIANCE, NEUTRAL_BOTTOM, NEUTRAL_CENTER, NEUTRAL_TOP, OPPONENT

### Community 30 - "Competition Integration Plan"
Cohesion: 0.22
Nodes (9): Bucket B Competition Additions, Field-Zone Hopper Gating, Flywheel, HomeIntake, Neutral Zone Boundary Decision D-6, RobotStateMachine, RunHopper, RunHopperBack (+1 more)

### Community 33 - "Leto Interface Architecture"
Cohesion: 0.25
Nodes (8): Aiming Package, IO Interface Architecture, leto_main Competition Behavior, leto_old_notused Target Architecture, Port-Forward Integration, Shooter IO, StateManager, Turret IO Abstraction

### Community 34 - "Leto Integration Risks"
Cohesion: 0.25
Nodes (8): CamPoseRejected Dashboard Signal, CAN ID Collision Audit, Multi-Tag First Pose Estimation, PhotonVision Pose Rejection, PhotonVisionIO, Silent Semantic Conflicts, TunerConstants, VisionTrialLogger

### Community 36 - "Phoenix Licensing and CAN"
Cohesion: 0.29
Nodes (7): CAN Bus Utilization, CAN FD, CANivore, CANivore Bus License, Phoenix Pro Licensing, Season Pass, Single Device License

### Community 38 - "Phoenix Tuner Diagnostics"
Cohesion: 0.33
Nodes (6): Device Blink Button, Device Details, Devices Page, Phoenix Diagnostic Server, Phoenix Tuner X, Temporary Diagnostic Server

### Community 39 - "Turret Integration Plan"
Cohesion: 0.33
Nodes (6): ductTapeCorrection, Turret, Turret Limit-Switch Zeroing, Turret Mechanical Angle Conversion, Turret PID Slots, Turret Soft Limits

### Community 40 - "WPILib License Terms"
Cohesion: 0.33
Nodes (6): Binary Redistribution Notice, Endorsement Restriction, FIRST and WPILib Contributors, Source Redistribution Notice, Warranty and Liability Disclaimer, WPILib License

### Community 42 - "Firmware and Dependency Versions"
Cohesion: 0.67
Nodes (4): Device Firmware, Firmware Field Upgrade, Phoenix 6 Vendordep, Version Mismatch

### Community 43 - "Driver Station and Imaging"
Cohesion: 0.50
Nodes (4): FRC Driver Station, FRC Game Tools, FRC Lock, roboRIO Imaging Tool

### Community 45 - "Shooter Calibration Integration"
Cohesion: 0.50
Nodes (4): Bucket C Deleted but Still Tuned, RangeFinder Calibration Port, ShooterConstants.scoringMeasurements, ToFAim

### Community 46 - "CAN Device Identification"
Cohesion: 0.67
Nodes (3): CAN Device Map, CAN ID, Duplicate CAN IDs

## Knowledge Gaps
- **61 isolated node(s):** `Team 6500 FRC Robot Project`, `Java 17`, `WPILib GradleRIO`, `Robot`, `RobotContainer` (+56 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 229 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **27 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `RobotStateMachine` connect `Robot State and Shot Calculation` to `Shooter Subsystems and Hardware`, `Swerve Commands and Characterization`, `Turret Aiming and Bindings`, `ShootFuel State Checks`, `Hopper Forward Command`, `Robot Lifecycle`, `Shooting Command Sequences`, `Drivetrain and Pose Types`, `Vision Pose Estimator`, `Drivetrain Telemetry`, `Range Calibration and Feeding`, `Flywheel Speed Control`, `Hopper and Reverse Controls`, `Shooter Dashboard Controls`, `Field Zones and Hopper Gating`?**
  _High betweenness centrality (0.135) - this node is a cross-community bridge._
- **What connects `Team 6500 FRC Robot Project`, `Java 17`, `WPILib GradleRIO` to the rest of the system?**
  _61 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Robot State and Shot Calculation` be split into smaller, more focused modules?**
  _Cohesion score 0.05441400304414003 - nodes in this community are weakly interconnected._
- **Why does `RobotContainer` connect `Robot Lifecycle` to `Robot State and Shot Calculation`, `Shooter Subsystems and Hardware`, `Swerve Commands and Characterization`, `Turret Aiming and Bindings`, `Climber and Indicator Lights`, `Intake Controls`, `Shooting Command Sequences`, `Vision Pose Estimator`, `Drivetrain Telemetry`, `Range Calibration and Feeding`, `Flywheel Speed Control`, `Hopper and Reverse Controls`, `PhotonVision Camera Inputs`?**
  _High betweenness centrality (0.072) - this node is a cross-community bridge._
- **Should `Shooter Subsystems and Hardware` be split into smaller, more focused modules?**
  _Cohesion score 0.050595238095238096 - nodes in this community are weakly interconnected._
- **Why does `PhotonVisionIO` connect `PhotonVision Camera Inputs` to `Swerve Commands and Characterization`, `Vision Camera Interfaces`, `Robot Lifecycle`, `Shooting Command Sequences`, `Vision Pose Estimator`, `Vision Input Contract`, `Vision Estimate Data`, `Vision Trial Logging`?**
  _High betweenness centrality (0.065) - this node is a cross-community bridge._
- **Should `Swerve Commands and Characterization` be split into smaller, more focused modules?**
  _Cohesion score 0.05589225589225589 - nodes in this community are weakly interconnected._