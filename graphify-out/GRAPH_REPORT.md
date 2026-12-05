# Graph Report - Rebuilt2026  (2026-12-05)

## Corpus Check
- 75 files · ~36,938 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 136 file(s) not represented in the graph (top: .path 109, .auto 11, .traj 9)
- WARNING: 136 of 212 files seen (64%) have no supported extractor and are missing from this graph entirely. It may look complete while representing only part of the codebase.

## Summary
- 776 nodes · 1558 edges · 40 communities (11 shown, 29 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 95 edges (avg confidence: 0.87)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `c83325b7`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- Vision.java
- TunerConstants
- Turret
- RobotStateMachine
- RobotStateMachine.java
- Phoenix Tuner X: A Beginner's Guide to Configuring an FRC Robot
- CommandSwerveDrivetrain
- Intake
- VisionTrialLogger
- PhotonVisionSimIO
- PhotonVisionIO.java
- Hopper
- SysIDUtil.java
- RobotStateMachine.java
- ClimbPole
- LedCANdle
- TestCamera
- Repository Guidelines
- edu.wpi.first.wpilibj2.command.SequentialCommandGroup
- RobotContainer.java
- Robot
- TunerSwerveDrivetrain
- BuildConstants
- ShooterValuesSenable
- ControllerRumble
- HopperConstants
- IntakeConstants
- LedConstants
- FlywheelConstants
- HoodConstants
- Flywheel
- BaselineTest
- DriveConstants

## God Nodes (most connected - your core abstractions)
1. `RobotStateMachine` - 78 edges
2. `Turret` - 43 edges
3. `Flywheel` - 41 edges
4. `CommandSwerveDrivetrain` - 31 edges
5. `PhotonVisionIO` - 30 edges
6. `PhotonVisionSimIO` - 29 edges
7. `Hopper` - 24 edges
8. `TunerConstants` - 22 edges
9. `Vision` - 22 edges
10. `VisionIO` - 22 edges

## Surprising Connections (you probably didn't know these)
- `1. Why this is not a normal `git merge`` --references--> `RangeFinder`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/utility/RangeFinder.java
- `2.3 Bucket C — Deleted on `leto_old_notused`, still edited on `leto_main` (highest semantic risk)` --references--> `VisionIO`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/subsystems/vision/VisionIO.java
- `Stage checklist` --references--> `TunerConstants`  [INFERRED]
  plans/LETO_MERGE_PROGRESS.md → src/main/java/frc/robot/generated/TunerConstants.java
- `2.2 Bucket B — `leto_main`-only additions (must be ported onto `leto_old_notused`'s tree)` --references--> `FieldZone`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/RobotStateMachine.java
- `3.4.2 RobotStateMachine.java — handle last` --references--> `FieldZone`  [INFERRED]
  plans/leto_merge_plan.md → src/main/java/frc/robot/RobotStateMachine.java

## Import Cycles
- None detected.

## Communities (40 total, 29 thin omitted)

### Community 0 - "Vision.java"
Cohesion: 0.06
Nodes (4): Constants, Main, Vision, VisionIO

### Community 1 - "TunerConstants"
Cohesion: 0.06
Nodes (8): Decision log, Findings during execution, Leto_old_notused Merge — Progress Tracker, Open questions (blocking) — mirrors plan §6, Snapshot at plan creation (2026-09-16), Stage checklist, Update, 2026-10-10, TunerConstants

### Community 2 - "Turret"
Cohesion: 0.08
Nodes (7): 2.4 Bucket D — Modified on both sides (real reconciliation, not deletion), 3.4.4 Turret.java — hardware-calibration behavior most at risk of silent loss, AlignTurretToHub, MoveTurret, SetTurretAngle, OIConstants, Turret

### Community 3 - "RobotStateMachine"
Cohesion: 0.06
Nodes (8): 2.2 Bucket B — `leto_main`-only additions (must be ported onto `leto_old_notused`'s tree), RobotStateMachine, RobotState, ACTIVE, INACTIVE, ShotSolution, PoseEstimate, RawFiducial

### Community 5 - "Phoenix Tuner X: A Beginner's Guide to Configuring an FRC Robot"
Cohesion: 0.05
Nodes (37): A device doesn't appear in Tuner, Actually moving a motor, Before you start, CAN bus utilization, Decide this first: Tuner or code?, Device shows as not licensed when it should be, Faults, and why sticky ones matter, Firmware or version mismatch errors (+29 more)

### Community 7 - "Intake"
Cohesion: 0.13
Nodes (3): HomeIntake, RunIntake, Intake

### Community 8 - "VisionTrialLogger"
Cohesion: 0.07
Nodes (24): 0.1 Scope and direction, 0.2 This is a planning document only, 0.3 Process conventions to carry into execution, 0.4 Reference points (as of 2026-09-16 — see §0.5 for what has moved since), 0.5 `leto_main` has moved since this plan was written (noted 2026-10-10), 0. Ground rules, 1. Why this is not a normal `git merge`, 2.1 Bucket A — `leto_old_notused`-only additions (accept as-is; `leto_main` has no equivalent) (+16 more)

### Community 10 - "PhotonVisionIO.java"
Cohesion: 0.08
Nodes (4): PhotonVisionIO, VisionCamera, VisionConstants, VisionEstimate

### Community 11 - "Hopper"
Cohesion: 0.06
Nodes (14): RunHopper, RunHopperBack, ShootingSequence, ShootingSequenceUTS, StaggerHopper, UpToSpeedHopperShoot, FieldZone, ALLIANCE (+6 more)

### Community 19 - "Repository Guidelines"
Cohesion: 0.22
Nodes (8): Build, Test, and Development Commands, Coding Style & Naming Conventions, Commit & Pull Request Guidelines, graphify, Project Structure & Module Organization, Repository Guidelines, Testing Guidelines, AlignTest

### Community 37 - "Flywheel"
Cohesion: 0.08
Nodes (3): CoolSnurbo, ShootFuel, Flywheel

## Knowledge Gaps
- **7 isolated node(s):** `ALLIANCE`, `NEUTRAL_BOTTOM`, `NEUTRAL_CENTER`, `NEUTRAL_TOP`, `OPPONENT` (+2 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 251 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **29 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `RobotStateMachine` connect `RobotStateMachine` to `Vision.java`, `Turret`, `RobotStateMachine.java`, `Flywheel`, `CommandSwerveDrivetrain`, `Hopper`, `RobotStateMachine.java`, `RobotContainer.java`?**
  _High betweenness centrality (0.204) - this node is a cross-community bridge._
- **What connects `ALLIANCE`, `NEUTRAL_BOTTOM`, `NEUTRAL_CENTER` to the rest of the system?**
  _7 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Vision.java` be split into smaller, more focused modules?**
  _Cohesion score 0.05893719806763285 - nodes in this community are weakly interconnected._
- **Why does `Turret` connect `Turret` to `RobotStateMachine`, `RobotStateMachine.java`, `Hopper`, `SysIDUtil.java`, `RobotStateMachine.java`?**
  _High betweenness centrality (0.072) - this node is a cross-community bridge._
- **Should `TunerConstants` be split into smaller, more focused modules?**
  _Cohesion score 0.06050420168067227 - nodes in this community are weakly interconnected._
- **Why does `CommandSwerveDrivetrain` connect `CommandSwerveDrivetrain` to `Vision.java`, `TunerConstants`, `RobotStateMachine`, `PhotonVisionIO.java`, `CommandSwerveDrivetrain.java`, `SysIDUtil.java`, `RobotStateMachine.java`, `edu.wpi.first.wpilibj2.command.Command`, `RobotContainer.java`, `TunerSwerveDrivetrain`?**
  _High betweenness centrality (0.066) - this node is a cross-community bridge._
- **Should `Turret` be split into smaller, more focused modules?**
  _Cohesion score 0.07536231884057971 - nodes in this community are weakly interconnected._