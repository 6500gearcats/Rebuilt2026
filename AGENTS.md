# Repository Guidelines

## Project Structure & Module Organization

This is Team 6500’s 2026 FRC robot project, built with Java 17 and WPILib GradleRIO. Robot code lives in `src/main/java/frc/robot/`. Start with `Robot.java` for lifecycle hooks and `RobotContainer.java` for controller bindings and autonomous setup. Put command implementations in `commands/`, mechanism and vision code in `subsystems/`, and shared helpers in `utility/`. CTRE swerve configuration lives in `generated/TunerConstants.java`.

The active robot wires only swerve drive and vision. Each subsystem keeps its hardware and tuning values in a neighboring constants file. PathPlanner reads and resets the vision estimator’s fused pose. Autonomous idles by default. The Fused pose dashboard field overlays the simulated drivetrain pose in simulation. Each configured camera reports connection status and accepted estimate age in seconds under Vision (-1 until its first estimate). Game-specific mechanisms and routines remain available as season references.

Deployable assets live in `src/main/deploy/`, including the active PathPlanner configuration under `pathplanner/`. Archived autos, paths, and Choreo trajectories live under `archive/2026/`. Vendor dependency manifests live in `vendordeps/`. Tests belong in `src/test/java/`.

## Build, Test, and Development Commands

Run the Gradle wrapper from the repository root. On Windows, use `gradlew.bat`.

- `./gradlew build` compiles the code, runs configured checks, and builds the robot JAR.
- `./gradlew test` runs the JUnit test task.
- `./gradlew simulateJava` starts the desktop robot simulator with the WPILib simulation GUI enabled.
- `./gradlew deploy` uploads robot code and deploy assets to the configured roboRIO. Confirm the target before deploying. The repository’s WPILib preferences specify team 6500.

## Coding Style & Naming Conventions

Match the indentation in the file you edit. For example, `Robot.java` uses two spaces and same-line opening braces. Use PascalCase for Java classes, lower camel case for methods and local variables, and lowercase package names. Follow neighboring conventions when editing hardware constants or member fields. Gradle configures no Java formatter or linter.

## Testing Guidelines

Use JUnit 5 with `@Test` methods and descriptive class names ending in `Test`, following `AlignTest`. Its example tests are commented out, and Gradle sets no coverage threshold. Run `./gradlew test` and verify that any new tests were discovered. For robot behavior changes, record what you verified in simulation or on the robot.

## Commit & Pull Request Guidelines

Recent commits use short, plain-language subjects, often lowercase, such as `fixed armageddon auto to not turn in trench`. Name the mechanism or autonomous routine you changed. In pull requests, describe the behavior change, link relevant issues when available, and include test or robot verification results. Attach screenshots or recordings when they clarify a dashboard or autonomous path change.

## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

When the user types `/graphify`, use the installed graphify skill or instructions before doing anything else.

Rules:
- When graphify-out/graph.json exists, run `graphify query "<question>"` before your first grep, search or source-file read for a codebase question, and put this rule in every subagent prompt that explores code. Read raw files only for lines the graph or an earlier read already located. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. When the answer is under a Markdown heading, `graphify section "<heading>"` prints that section's text, so the .md need not be opened. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- Dirty graphify-out/ files are expected after hooks or incremental updates; dirty graph files are not a reason to skip graphify. Only skip graphify if the task is about stale or incorrect graph output, or the user explicitly says not to use it.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).
- A committed graphify-out/graph.json is rewritten whole on every build, so a large diff to it in a pull request is expected. Do not flag it as churn or suggest skipping the graph rebuild or its hooks.
