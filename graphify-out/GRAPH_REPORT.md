# Graph Report - SwerveBase-CTRE-2027  (2026-11-28)

## Corpus Check
- 49 files · ~26,057 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 590 nodes · 1494 edges · 28 communities (10 shown, 18 thin omitted)
- Extraction: 89% EXTRACTED · 10% INFERRED · 0% AMBIGUOUS · INFERRED: 156 edges (avg confidence: 0.85)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- Vision Estimator & Tests
- Robot Commands & OpModes
- Fault Logging
- Swerve Drive Control
- Holonomic Path Control
- Choreo Autos & Field Frame
- Input Streams & Filters
- CI & Architecture Docs
- Agent Rules (AGENTS.md)
- Tuner Module Configs
- CTRE Device Utilities
- Units & Geometry
- Swerve Module Physics
- Test Teardown & Telemetry
- Constants & CAN Ports
- 2027 Logging Design
- Robot Entry Point
- CTRE Drivetrain Base
- Superstructure Stub

## God Nodes (most connected - your core abstractions)
1. `Swerve` - 82 edges
2. `Fault` - 31 edges
3. `Robot` - 31 edges
4. `TunerConstants` - 26 edges
5. `VisionPoseEstimatorTest` - 26 edges
6. `FaultLogger` - 25 edges
7. `HolonomicController` - 24 edges
8. `FaultType` - 22 edges
9. `VisionPoseEstimator` - 22 edges
10. `InputStream` - 20 edges

## Surprising Connections (you probably didn't know these)
- `Pre-match Self-Check` --references--> `SelfChecked`  [INFERRED]
  README.md → src/main/java/frc/lib/subsystem/SelfChecked.java
- `VisionPoseEstimator (README feature)` --references--> `VisionPoseEstimator`  [INFERRED]
  README.md → src/main/java/frc/robot/utils/VisionPoseEstimator.java
- `Device Fault Logging` --references--> `FaultLogger`  [INFERRED]
  README.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Hardware Safety Guardrails (no guessed CAN IDs, keep current limits)` --semantically_similar_to--> `Migration risks and anti-goals`  [INFERRED] [semantically similar]
  AGENTS.md → docs/superpowers/specs/2026-11-28-wpilib-2027-migration-design.md
- `Git Rules (never run git unless told)` --conceptually_related_to--> `WPILib 2027 Migration Implementation Plan`  [AMBIGUOUS]
  AGENTS.md → docs/superpowers/plans/2026-11-28-wpilib-2027-migration.md

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **CI Pipeline** — _github_workflows_main_ci_workflow, _github_workflows_main_spotless_job, _github_workflows_main_build_job, _github_workflows_main_wpilib_roborio_cross_container [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Core pieces of the Commands v3 / OpModeRobot migration** — commands_v3, opmoderobot, choreo_v3_auto_runner, swerve_subsystem, field_frame_center_red [INFERRED 0.85]
- **Components converting to Center/Red frame** — field_frame_center_red, vision_pose_estimator, swerve_subsystem, choreo_v3_auto_runner [EXTRACTED 1.00]

## Communities (28 total, 18 thin omitted)

### Community 0 - "Vision Estimator & Tests"
Cohesion: 0.07
Nodes (5): FieldConstants, VisionPoseEstimate, VisionPoseEstimator, VisionPoseEstimatorConstants, VisionPoseEstimatorTest

### Community 1 - "Robot Commands & OpModes"
Cohesion: 0.06
Nodes (16): SysId, AutoOpModes, Example, CommandOpMode, TeleopDrive, CalculateMOI, CalculateMotorMaxSpeedAndTorque, ClearFaults (+8 more)

### Community 2 - "Fault Logging"
Cohesion: 0.08
Nodes (12): FaultLogger, FaultReporter, Fault, FaultsTable, FaultType, ERROR, INFO, WARNING (+4 more)

### Community 3 - "Swerve Drive Control"
Cohesion: 0.06
Nodes (5): UnitTestingUtil, Swerve, WheelRadiusCharacterizationState, CommandOpMode, SwerveDefenseModeTest

### Community 4 - "Holonomic Path Control"
Cohesion: 0.09
Nodes (3): FilteredPIDController, FieldFrame, HolonomicController

### Community 5 - "Choreo Autos & Field Frame"
Cohesion: 0.08
Nodes (4): GcStatsCollector, Autos, AutosTest, FieldFrameTest

### Community 7 - "CI & Architecture Docs"
Cohesion: 0.09
Nodes (17): build Job (gradlew build), CI Workflow (main.yml), spotless Job (gradlew spotlessCheck), wpilib/roborio-cross-ubuntu:2025-24.04 Container, AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging) (+9 more)

### Community 8 - "Agent Rules (AGENTS.md)"
Cohesion: 0.14
Nodes (16): AGENTS.md (FRC Robot Codebase guide), Build and Verification Commands (gradlew build/test/spotless), Architecture and Directory Map, Git Rules (never run git unless told), Hardware Safety Guardrails (no guessed CAN IDs, keep current limits), CLAUDE.md (pointer to AGENTS.md), WPILib Commands v3 (org.wpilib.command3), WPILib 2027 Migration Implementation Plan (+8 more)

### Community 20 - "Constants & CAN Ports"
Cohesion: 0.29
Nodes (3): Constants, Ports, VisionConstants

### Community 21 - "2027 Logging Design"
Cohesion: 0.50
Nodes (3): FMS file-only telemetry backend switch, Tunable pose PID gains (HolonomicController), FaultLogger publishing via WPILib Alert

## Ambiguous Edges - Review These
- `WPILib 2027 Migration Implementation Plan` → `Git Rules (never run git unless told)`  [AMBIGUOUS]
  AGENTS.md · relation: conceptually_related_to

## Knowledge Gaps
- **19 isolated node(s):** `spotless Job (gradlew spotlessCheck)`, `AprilTag Vision Processing`, `Choreo`, `CTRE Swerve Generator`, `Epilogue (data logging)` (+14 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 123 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **18 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve Drive Control` to `Vision Estimator & Tests`, `Robot Commands & OpModes`, `Fault Logging`, `Holonomic Path Control`, `Choreo Autos & Field Frame`, `Input Streams & Filters`, `CI & Architecture Docs`, `Test Setup & Robot Init`, `CTRE Device Utilities`, `OpModeRobot & Telemetry`, `Swerve Module Physics`, `Tuner Drivetrain Constants`, `Sim & Scheduler Testing`, `CTRE Drivetrain Base`?**
  _High betweenness centrality (0.181) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Fault` (e.g. with `.faultEquality()` and `.attempt()`) actually correct?**
  _`Fault` has 6 INFERRED edges - model-reasoned connections that need verification._
- **What connects `spotless Job (gradlew spotlessCheck)`, `AprilTag Vision Processing`, `Choreo` to the rest of the system?**
  _19 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Vision Estimator & Tests` be split into smaller, more focused modules?**
  _Cohesion score 0.0744047619047619 - nodes in this community are weakly interconnected._
- **Why does `Robot` connect `Robot Commands & OpModes` to `Vision Estimator & Tests`, `Swerve Drive Control`, `Holonomic Path Control`, `Choreo Autos & Field Frame`, `Test Setup & Robot Init`, `OpModeRobot & Telemetry`, `Swerve Module Physics`, `Test Teardown & Telemetry`?**
  _High betweenness centrality (0.075) - this node is a cross-community bridge._
- **Should `Robot Commands & OpModes` be split into smaller, more focused modules?**
  _Cohesion score 0.06240084611316764 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `WPILib 2027 Migration Implementation Plan` and `Git Rules (never run git unless told)`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._