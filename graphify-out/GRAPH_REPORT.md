# Graph Report - SwerveBase-CTRE-2027  (2026-12-01)

## Corpus Check
- 64 files · ~33,439 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 7 file(s) not represented in the graph (top: (none) 2, .jar 1, .properties 1)

## Summary
- 720 nodes · 1758 edges · 27 communities (21 shown, 6 thin omitted)
- Extraction: 88% EXTRACTED · 12% INFERRED · 0% AMBIGUOUS · INFERRED: 219 edges (avg confidence: 0.86)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `25e520f0`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- Vision Estimator & Docs
- Tests & Choreo Data
- Swerve
- Autos.java
- FaultLogger.java
- AdvancedMechanism
- Robot
- Tuner Configs & Swerve Tuning
- Input Streams & Filters
- Constants & CAN
- Features Overview
- Robot loop and OpModes
- Safety & OpMode Concepts
- Guides Index & Scopes
- HolonomicController
- Agent Rules
- Field Frame & Choreo Format
- .robotPeriodic
- Core Classes in Docs
- Autos Guide
- Auto Flow Concepts
- Robot Entry Point
- Superstructure Stub
- Deploy Directory

## God Nodes (most connected - your core abstractions)
1. `Swerve` - 82 edges
2. `Robot` - 40 edges
3. `Fault` - 31 edges
4. `TunerConstants` - 29 edges
5. `FaultLogger` - 26 edges
6. `VisionPoseEstimatorTest` - 26 edges
7. `CommandOpMode` - 25 edges
8. `HolonomicController` - 24 edges
9. `VisionPoseEstimator` - 22 edges
10. `FaultType` - 21 edges

## Surprising Connections (you probably didn't know these)
- `Field coordinates (Center/Red)` --references--> `FieldConstants`  [INFERRED]
  docs/guides/overview.md → src/main/java/frc/robot/Constants.java
- `5. Slip current and autos` --references--> `SwerveConstants`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/Constants.java
- `Logging and live values` --references--> `FaultLogger`  [INFERRED]
  docs/guides/overview.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Device Fault Logging` --references--> `FaultLogger`  [INFERRED]
  README.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Adding a camera` --references--> `VisionConstants`  [INFERRED]
  docs/guides/vision-photonvision.md → src/main/java/frc/robot/Constants.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Commands v3 core model (Mechanism, coroutine, OpMode, scope)** — docs_guides_commands_v3_mechanism, docs_guides_commands_v3_coroutine, docs_guides_robot_loop_and_opmodes_opmode, docs_guides_robot_loop_and_opmodes_binding_scope [EXTRACTED 1.00]
- **Blue-corner to Center/Red frame conversion pipeline** — docs_guides_overview_fieldframe, docs_guides_autos_choreo_autos_followtrajectory, docs_guides_vision_photonvision_visionposeestimator, docs_guides_robot_loop_and_opmodes_field_centric_driving [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]

## Communities (27 total, 6 thin omitted)

### Community 0 - "Vision Estimator & Docs"
Cohesion: 0.07
Nodes (14): Adding a camera, Filters, How an estimate is made, Known issues / TODOs, Logging, Setup, Simulation, Vision with PhotonVision (+6 more)

### Community 1 - "Tests & Choreo Data"
Cohesion: 0.06
Nodes (3): CommandOpModeTest, CommandOpMode, RobotTest

### Community 2 - "Swerve"
Cohesion: 0.06
Nodes (6): Testing commands, SelfChecked, UnitTestingUtil, Swerve, WheelRadiusCharacterizationState, SwerveDefenseModeTest

### Community 3 - "Autos.java"
Cohesion: 0.10
Nodes (5): How an auto runs, Autos, FieldFrame, AutosTest, FieldFrameTest

### Community 4 - "FaultLogger.java"
Cohesion: 0.07
Nodes (11): FaultLogger, FaultReporter, Fault, FaultsTable, FaultType, ERROR, INFO, WARNING (+3 more)

### Community 5 - "AdvancedMechanism"
Cohesion: 0.11
Nodes (4): AdvancedMechanism, TeleopDrive, AdvancedMechanismTest, TestImpl

### Community 6 - "Robot"
Cohesion: 0.07
Nodes (30): SysId, Test, FORWARD_DYNAMIC, FORWARD_QUASISTATIC, REVERSE_DYNAMIC, REVERSE_QUASISTATIC, AutoOpModes, Example (+22 more)

### Community 7 - "Tuner Configs & Swerve Tuning"
Cohesion: 0.05
Nodes (12): 1. Phoenix Tuner X swerve generator, 2. Wheel radius characterization, 3. SysId, 4. Chassis MOI and Choreo limits, 5. Slip current and autos, Getting the data into SysId, Reading the results, Running (+4 more)

### Community 9 - "Input Streams & Filters"
Cohesion: 0.06
Nodes (3): GcStatsCollector, InputStream, TimeoutLinearFilter

### Community 10 - "Constants & CAN"
Cohesion: 0.08
Nodes (17): Arm / wrist, Elevator, Shortcut without SysId, Step 1: write the SysId routine, Step 2: run it and get the log, Step 3: load it in SysId, Step 4: read the results, Step 5: put the gains in and finish by hand (+9 more)

### Community 11 - "Features Overview"
Cohesion: 0.14
Nodes (12): AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging), Epilogue (data logging), Photon Vision, SignalLogger (device logging), SwerveBase-CTRE Project (+4 more)

### Community 12 - "Robot loop and OpModes"
Cohesion: 0.24
Nodes (8): Bindings and default commands, CommandOpMode, Driver bindings, Enabled vs disabled, Field-centric driving, Lifecycle, OpModes, Robot loop and OpModes

### Community 13 - "Safety & OpMode Concepts"
Cohesion: 0.18
Nodes (10): OpMode (@Teleop/@Autonomous/@Utility), Feedforward and PID gains (kS kV kA kG kP kD), Motion Magic position control, SensorToMechanismRatio (mechanism-unit gains), SysId.fullRoutine, SysId workflow (routine, hoot log, Tuner X convert, analyze), Chassis MOI calculation and Choreo limits, Swerve SysId routines (Translation/Steer/Rotation) (+2 more)

### Community 14 - "Guides Index & Scopes"
Cohesion: 0.26
Nodes (4): Binding and default command scope (global/OpMode/command), CI workflow (spotless + build), build CI job (gradlew build, Java 25), spotless CI job

### Community 15 - "HolonomicController"
Cohesion: 0.08
Nodes (8): Commands v3, Mechanisms (was Subsystem), Sequences and cleanup, Stopping on a condition, Triggers and default commands, Writing a command, FilteredPIDController, HolonomicController

### Community 16 - "Agent Rules"
Cohesion: 0.16
Nodes (10): AGENTS.md (agent rules), Architecture and directory map, CLAUDE.md (points to AGENTS.md), Coroutine commands (yield/wait/await/fork/park), UnitTestingUtil (scheduler test helpers), v2 to v3 cheat sheet, Defense mode, WPILib 2027 migration implementation plan (+2 more)

### Community 17 - "Field Frame & Choreo Format"
Cohesion: 0.20
Nodes (11): Choreo 2027 alpha 3 (2026-format blue-corner paths), Center/Red field coordinate frame, Constants (field, vision, gains), FieldFrame (blue-corner to Center/Red converter), Running in simulation workflow, CTRE addVisionMeasurement fusion, Utils.fpgaToCurrentTime removed (local shortcut replacement), VisionConstants (cameras, thresholds) (+3 more)

### Community 18 - ".robotPeriodic"
Cohesion: 0.13
Nodes (12): Build and checks, Field coordinates (Center/Red), How the pieces connect, Logging and live values, Overview, Project layout, Running in simulation, The loop: where periodic code goes (+4 more)

### Community 19 - "Core Classes in Docs"
Cohesion: 0.24
Nodes (9): HolonomicController (pose correction), AdvancedMechanism (faults and self-check base), Mechanism interface (replaces Subsystem), DogLog / Epilogue logging and tunables, FaultLogger and AdvancedMechanism faults (WPILib Alerts), Robot (OpModeRobot), Swerve mechanism, robotPeriodic loop (mechanism periodic + Scheduler.run) (+1 more)

### Community 20 - "Autos Guide"
Cohesion: 0.29
Nodes (7): Adding an auto, Autos with Choreo, Making a path, Not supported yet, Picking autos, Troubleshooting, Versions

### Community 21 - "Auto Flow Concepts"
Cohesion: 0.33
Nodes (3): AutoOpModes (DS OpMode list is the auto chooser), Autos.followTrajectory, Plan review focus (red auto, disable mid-auto, vision frame, FMS, fault clear)

## Knowledge Gaps
- **32 isolated node(s):** `FORWARD_QUASISTATIC`, `REVERSE_QUASISTATIC`, `FORWARD_DYNAMIC`, `REVERSE_DYNAMIC`, `INFO` (+27 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 173 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **6 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve` to `Vision Estimator & Docs`, `Tests & Choreo Data`, `Autos.java`, `FaultLogger.java`, `Robot`, `Tuner Configs & Swerve Tuning`, `Input Streams & Filters`, `HolonomicController`?**
  _High betweenness centrality (0.202) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Fault` (e.g. with `.faultEquality()` and `.attempt()`) actually correct?**
  _`Fault` has 6 INFERRED edges - model-reasoned connections that need verification._
- **What connects `FORWARD_QUASISTATIC`, `REVERSE_QUASISTATIC`, `FORWARD_DYNAMIC` to the rest of the system?**
  _32 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Vision Estimator & Docs` be split into smaller, more focused modules?**
  _Cohesion score 0.06506849315068493 - nodes in this community are weakly interconnected._
- **Why does `Robot` connect `Robot` to `Vision Estimator & Docs`, `Tests & Choreo Data`, `Swerve`, `Autos.java`, `Input Streams & Filters`, `HolonomicController`, `.robotPeriodic`?**
  _High betweenness centrality (0.113) - this node is a cross-community bridge._
- **Should `Tests & Choreo Data` be split into smaller, more focused modules?**
  _Cohesion score 0.05878084179970972 - nodes in this community are weakly interconnected._
- **Why does `TunerConstants` connect `Tuner Configs & Swerve Tuning` to `Tests & Choreo Data`, `Swerve`, `Autos.java`, `Input Streams & Filters`, `Constants & CAN`, `.robotPeriodic`?**
  _High betweenness centrality (0.080) - this node is a cross-community bridge._