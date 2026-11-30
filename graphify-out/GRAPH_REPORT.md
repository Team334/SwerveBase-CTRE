# Graph Report - SwerveBase-CTRE-2027  (2026-11-29)

## Corpus Check
- 55 files · ~26,232 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 7 file(s) not represented in the graph (top: (none) 2, .jar 1, .properties 1)

## Summary
- 605 nodes · 1516 edges · 27 communities (10 shown, 17 thin omitted)
- Extraction: 89% EXTRACTED · 11% INFERRED · 0% AMBIGUOUS · INFERRED: 166 edges (avg confidence: 0.84)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `e8e76d60`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- CTRE Devices & Fault Tests
- Vision Estimator & Tests
- Robot & OpModeRobot Setup
- HolonomicController
- Robot.java
- Tuner Module Configs
- AdvancedMechanism & Faults
- Agent Directory Map
- Autos.java
- Input Streams & Filters
- Agent v3 & Safety Rules
- Swerve
- CI & Feature Docs
- TimeoutLinearFilter
- FilteredPIDController
- 2027 Logging Design
- Robot Entry Point
- Superstructure Stub
- Hardware Guardrails
- Migration Risks
- CLAUDE.md Pointer

## God Nodes (most connected - your core abstractions)
1. `Swerve` - 82 edges
2. `Fault` - 31 edges
3. `Robot` - 30 edges
4. `TunerConstants` - 26 edges
5. `VisionPoseEstimatorTest` - 26 edges
6. `FaultLogger` - 25 edges
7. `HolonomicController` - 24 edges
8. `VisionPoseEstimator` - 22 edges
9. `FaultType` - 21 edges
10. `InputStream` - 20 edges

## Surprising Connections (you probably didn't know these)
- `Device Fault Logging` --references--> `FaultLogger`  [INFERRED]
  README.md → src/main/java/frc/lib/fault/FaultLogger.java
- `VisionPoseEstimator (README feature)` --references--> `VisionPoseEstimator`  [INFERRED]
  README.md → src/main/java/frc/robot/utils/VisionPoseEstimator.java
- `WPILib BSD License` --conceptually_related_to--> `OpModeRobot and annotated OpModes`  [INFERRED]
  WPILib-License.md → docs/superpowers/specs/2026-11-28-wpilib-2027-migration-design.md
- `wpilib/roborio-cross-ubuntu:2025-24.04 Container` --conceptually_related_to--> `RoboRIO Deploy Directory`  [INFERRED]
  .github/workflows/main.yml → src/main/deploy/example.txt
- `WPILib 2027 Migration Implementation Plan` --references--> `Commands v3 Rules`  [EXTRACTED]
  docs/superpowers/plans/2026-11-28-wpilib-2027-migration.md → AGENTS.md

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **CI Pipeline** — _github_workflows_main_ci_workflow, _github_workflows_main_spotless_job, _github_workflows_main_build_job, _github_workflows_main_wpilib_roborio_cross_container [EXTRACTED 1.00]
- **Components converting to Center/Red frame** — field_frame_center_red, vision_pose_estimator, swerve_subsystem, choreo_v3_auto_runner [EXTRACTED 1.00]
- **Commands v3 coroutine rules** — agents_commands_v3_rules, agents_cooperative_yielding, agents_no_blocking_io, agents_cleanup_rule [INFERRED 0.75]
- **Core pieces of the Commands v3 / OpModeRobot migration** — commands_v3, opmoderobot, choreo_v3_auto_runner, swerve_subsystem, field_frame_center_red [INFERRED 0.85]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]

## Communities (27 total, 17 thin omitted)

### Community 0 - "CTRE Devices & Fault Tests"
Cohesion: 0.07
Nodes (11): FaultLogger, FaultReporter, Fault, FaultsTable, FaultType, ERROR, INFO, WARNING (+3 more)

### Community 1 - "Vision Estimator & Tests"
Cohesion: 0.06
Nodes (7): FieldConstants, FieldFrame, VisionPoseEstimate, VisionPoseEstimator, VisionPoseEstimatorConstants, FieldFrameTest, VisionPoseEstimatorTest

### Community 2 - "Robot & OpModeRobot Setup"
Cohesion: 0.07
Nodes (3): AutosTest, CommandOpModeTest, RobotTest

### Community 5 - "Robot.java"
Cohesion: 0.05
Nodes (17): GcStatsCollector, SysId, AutoOpModes, Example, CommandOpMode, TeleopDrive, CalculateMOI, CalculateMotorMaxSpeedAndTorque (+9 more)

### Community 7 - "AdvancedMechanism & Faults"
Cohesion: 0.10
Nodes (3): AdvancedMechanism, AdvancedMechanismTest, TestImpl

### Community 8 - "Agent Directory Map"
Cohesion: 0.08
Nodes (14): Architecture and Directory Map, commands directory, deploy directory, frc lib directory, generated directory, graphify-out directory, mechanisms directory, test directory (+6 more)

### Community 11 - "Agent v3 & Safety Rules"
Cohesion: 0.09
Nodes (17): Build and Verification Commands, CTRE Motor Software and Hardware, gradlew build, gradlew deploy, gradlew test, Project Overview, gradlew spotlessApply, SystemCore Controller (+9 more)

### Community 12 - "Swerve"
Cohesion: 0.07
Nodes (6): SelfChecked, UnitTestingUtil, Swerve, WheelRadiusCharacterizationState, CommandOpMode, SwerveDefenseModeTest

### Community 13 - "CI & Feature Docs"
Cohesion: 0.11
Nodes (16): build Job (gradlew build), CI Workflow (main.yml), spotless Job (gradlew spotlessCheck), wpilib/roborio-cross-ubuntu:2025-24.04 Container, AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging) (+8 more)

### Community 19 - "2027 Logging Design"
Cohesion: 0.50
Nodes (3): FMS file-only telemetry backend switch, Tunable pose PID gains (HolonomicController), FaultLogger publishing via WPILib Alert

## Ambiguous Edges - Review These
- `Vendor Libraries (placeholder list)` → `Project Overview`  [AMBIGUOUS]
  AGENTS.md · relation: references

## Knowledge Gaps
- **31 isolated node(s):** `INFO`, `WARNING`, `ERROR`, `VisionPoseEstimator (PhotonVision, Field-based)`, `gradlew deploy` (+26 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 138 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **17 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve` to `CTRE Devices & Fault Tests`, `Vision Estimator & Tests`, `Robot & OpModeRobot Setup`, `Swerve.java`, `HolonomicController`, `Robot.java`, `Tuner Module Configs`, `AdvancedMechanism & Faults`, `Autos.java`, `TimeoutLinearFilter`, `FilteredPIDController`, `.driveTo`?**
  _High betweenness centrality (0.174) - this node is a cross-community bridge._
- **Are the 6 inferred relationships involving `Fault` (e.g. with `.faultEquality()` and `.attempt()`) actually correct?**
  _`Fault` has 6 INFERRED edges - model-reasoned connections that need verification._
- **What connects `INFO`, `WARNING`, `ERROR` to the rest of the system?**
  _31 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `CTRE Devices & Fault Tests` be split into smaller, more focused modules?**
  _Cohesion score 0.06961770623742455 - nodes in this community are weakly interconnected._
- **Why does `Robot` connect `Robot.java` to `CTRE Devices & Fault Tests`, `Vision Estimator & Tests`, `Robot & OpModeRobot Setup`, `Swerve.java`, `HolonomicController`, `AdvancedMechanism & Faults`, `Autos.java`, `Swerve`?**
  _High betweenness centrality (0.071) - this node is a cross-community bridge._
- **Should `Vision Estimator & Tests` be split into smaller, more focused modules?**
  _Cohesion score 0.058519793459552494 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Vendor Libraries (placeholder list)` and `Project Overview`?**
  _Edge tagged AMBIGUOUS (relation: references) - confidence is low._