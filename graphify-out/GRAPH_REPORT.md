# Graph Report - Rebuilt2026  (2026-12-04)

## Corpus Check
- 76 files · ~37,013 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 136 file(s) not represented in the graph (top: .path 109, .auto 11, .traj 9)
- WARNING: 136 of 213 files seen (64%) have no supported extractor and are missing from this graph entirely. It may look complete while representing only part of the codebase.

## Summary
- 774 nodes · 1565 edges · 52 communities (11 shown, 41 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 95 edges (avg confidence: 0.87)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `0af4c2d4`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- PhotonVisionSimIO
- TunerConstants
- Turret
- RobotStateMachine
- Phoenix Tuner X: A Beginner's Guide to Configuring an FRC Robot
- CommandSwerveDrivetrain
- Intake
- VisionTrialLogger
- ClimbPole
- PhotonVisionIO.java
- RunHopper
- SysIDUtil.java
- smartdashboard
- Vision
- LedCANdle
- TestCamera
- RobotStateMachine.java
- Hood
- .periodic
- edu.wpi.first.math.geometry.Pose2d
- RobotContainer
- Robot
- TunerSwerveDrivetrain
- BuildConstants
- ShooterValuesSenable
- ControllerRumble
- ClimberConstants
- HopperConstants
- IntakeConstants
- LedConstants
- FlywheelConstants
- HoodConstants
- Hopper
- Flywheel
- RunHopperBack
- FieldZone
- CoolSnurbo
- BaselineTest
- RobotContainer.java
- ShootFuel
- RobotState
- DriveConstants

## God Nodes (most connected - your core abstractions)
1. `RobotStateMachine` - 80 edges
2. `Turret` - 43 edges
3. `Flywheel` - 40 edges
4. `PhotonVisionIO` - 32 edges
5. `PhotonVisionSimIO` - 31 edges
6. `CommandSwerveDrivetrain` - 31 edges
7. `Vision` - 27 edges
8. `VisionIO` - 26 edges
9. `Hopper` - 24 edges
10. `TunerConstants` - 22 edges

## Surprising Connections (you probably didn't know these)
- `2.3 Bucket C — Deleted on `leto_old_notused`, still edited on `leto_main` (highest semantic risk)` --references--> `VisionIO`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/subsystems/vision/VisionIO.java
- `1. Why this is not a normal `git merge`` --references--> `RangeFinder`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/utility/RangeFinder.java
- `3.4.1 PhotonVisionIO.java — parallel evolution of the same feature` --references--> `VisionTrialLogger`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/subsystems/vision/photonvision/PhotonVisionIO.java
- `Stage checklist` --references--> `TunerConstants`  [INFERRED]
  plans/LETO_MERGE_PROGRESS.md → src/main/java/frc/robot/generated/TunerConstants.java
- `2.2 Bucket B — `leto_main`-only additions (must be ported onto `leto_old_notused`'s tree)` --references--> `FieldZone`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/RobotStateMachine.java

## Import Cycles
- None detected.

## Communities (52 total, 41 thin omitted)

### Community 1 - "TunerConstants"
Cohesion: 0.06
Nodes (8): Decision log, Findings during execution, Leto_old_notused Merge — Progress Tracker, Open questions (blocking) — mirrors plan §6, Snapshot at plan creation (2026-09-16), Stage checklist, Update, 2026-10-10, TunerConstants

### Community 2 - "Turret"
Cohesion: 0.08
Nodes (5): 3.4.4 Turret.java — hardware-calibration behavior most at risk of silent loss, AlignTurretToHub, MoveTurret, SetTurretAngle, Turret

### Community 5 - "Phoenix Tuner X: A Beginner's Guide to Configuring an FRC Robot"
Cohesion: 0.05
Nodes (37): A device doesn't appear in Tuner, Actually moving a motor, Before you start, CAN bus utilization, Decide this first: Tuner or code?, Device shows as not licensed when it should be, Faults, and why sticky ones matter, Firmware or version mismatch errors (+29 more)

### Community 7 - "Intake"
Cohesion: 0.13
Nodes (3): HomeIntake, RunIntake, Intake

### Community 8 - "VisionTrialLogger"
Cohesion: 0.08
Nodes (21): 0.1 Scope and direction, 0.2 This is a planning document only, 0.3 Process conventions to carry into execution, 0.4 Reference points (as of 2026-09-16 — see §0.5 for what has moved since), 0.5 `leto_main` has moved since this plan was written (noted 2026-10-10), 0. Ground rules, 1. Why this is not a normal `git merge`, 3.4.1 PhotonVisionIO.java — parallel evolution of the same feature (+13 more)

### Community 10 - "PhotonVisionIO.java"
Cohesion: 0.07
Nodes (4): PhotonVisionIO, VisionCamera, VisionConstants, VisionEstimate

### Community 11 - "RunHopper"
Cohesion: 0.18
Nodes (3): RunHopper, StaggerHopper, UncoolSnurbo

### Community 15 - "smartdashboard"
Cohesion: 0.23
Nodes (3): ShootingSequence, ShootingSequenceUTS, RangeFinder

### Community 19 - "RobotStateMachine.java"
Cohesion: 0.06
Nodes (16): Build, Test, and Development Commands, Coding Style & Naming Conventions, Commit & Pull Request Guidelines, graphify, Project Structure & Module Organization, Repository Guidelines, Testing Guidelines, 2.1 Bucket A — `leto_old_notused`-only additions (accept as-is; `leto_main` has no equivalent) (+8 more)

### Community 40 - "FieldZone"
Cohesion: 0.22
Nodes (6): FieldZone, ALLIANCE, NEUTRAL_BOTTOM, NEUTRAL_CENTER, NEUTRAL_TOP, OPPONENT

### Community 50 - "RobotState"
Cohesion: 0.43
Nodes (3): RobotState, ACTIVE, INACTIVE

## Knowledge Gaps
- **7 isolated node(s):** `ALLIANCE`, `NEUTRAL_BOTTOM`, `NEUTRAL_CENTER`, `NEUTRAL_TOP`, `OPPONENT` (+2 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 253 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **41 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `RobotStateMachine` connect `RobotStateMachine` to `Turret`, `Hood.java`, `CommandSwerveDrivetrain`, `RunHopper`, `smartdashboard`, `Vision`, `RobotStateMachine.java`, `Hood`, `.periodic`, `edu.wpi.first.math.geometry.Pose2d`, `RobotContainer`, `Hopper`, `Flywheel`, `.updateTargetPose`, `RunHopperBack`, `FieldZone`, `Flywheel.java`, `ShootFuel`, `RobotState`?**
  _High betweenness centrality (0.206) - this node is a cross-community bridge._
- **What connects `ALLIANCE`, `NEUTRAL_BOTTOM`, `NEUTRAL_CENTER` to the rest of the system?**
  _7 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `PhotonVisionSimIO` be split into smaller, more focused modules?**
  _Cohesion score 0.08961593172119488 - nodes in this community are weakly interconnected._
- **Why does `Vision` connect `Vision` to `PhotonVisionSimIO`, `RobotStateMachine`, `Hood.java`, `PhotonVisionIO.java`, `BaselineTest`, `BaselineTest.java`, `RobotContainer.java`, `RobotStateMachine.java`, `edu.wpi.first.math.geometry.Pose2d`, `RobotContainer`?**
  _High betweenness centrality (0.091) - this node is a cross-community bridge._
- **Should `TunerConstants` be split into smaller, more focused modules?**
  _Cohesion score 0.06050420168067227 - nodes in this community are weakly interconnected._
- **Why does `Turret` connect `Turret` to `RobotStateMachine`, `Hood.java`, `SysIDUtil.java`, `smartdashboard`, `RobotStateMachine.java`?**
  _High betweenness centrality (0.069) - this node is a cross-community bridge._
- **Should `Turret` be split into smaller, more focused modules?**
  _Cohesion score 0.07712765957446809 - nodes in this community are weakly interconnected._