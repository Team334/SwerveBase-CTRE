# Graph Report - SwerveBase-CTRE-2027  (2026-11-29)

## Corpus Check
- 12 files · ~26,064 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 625 nodes · 1426 edges · 30 communities (9 shown, 21 thin omitted)
- Extraction: 91% EXTRACTED · 9% INFERRED · 0% AMBIGUOUS · INFERRED: 123 edges (avg confidence: 0.84)
- Token cost: 0 input · 0 output

## Community Hubs (Navigation)
- CTRE Devices & Fault Tests
- Vision Estimator & Tests
- Robot & OpModeRobot Setup
- Swerve Module Physics
- Holonomic Path Control
- OpModes & Controller
- Tuner Module Configs
- AdvancedMechanism & Faults
- Agent Directory Map
- Choreo Autos & Field Frame
- Input Streams & Filters
- Agent v3 & Safety Rules
- Swerve Drive Requests
- CI & Feature Docs
- Test Utilities & Defense
- CommandOpMode
- Swerve Pose & Heading
- 2027 Logging Design
- Mechanism Interface
- Robot Entry Point
- Superstructure Stub
- Hardware Guardrails
- Migration Risks
- CLAUDE.md Pointer

## God Nodes (most connected - your core abstractions)
1. `Swerve` - 82 edges
2. `Robot` - 31 edges
3. `VisionPoseEstimatorTest` - 26 edges
4. `TunerConstants` - 26 edges
5. `HolonomicController` - 22 edges
6. `VisionPoseEstimator` - 20 edges
7. `FaultLogger` - 20 edges
8. `InputStream` - 18 edges
9. `SwerveConstants` - 17 edges
10. `Fault` - 17 edges

## Surprising Connections (you probably didn't know these)
- `VisionPoseEstimator (README feature)` --references--> `VisionPoseEstimator`  [INFERRED]
  README.md → src/main/java/frc/robot/utils/VisionPoseEstimator.java
- `Device Fault Logging` --references--> `FaultLogger`  [INFERRED]
  README.md → src/main/java/frc/lib/fault/FaultLogger.java
- `wpilib/roborio-cross-ubuntu:2025-24.04 Container` --conceptually_related_to--> `RoboRIO Deploy Directory`  [INFERRED]
  .github/workflows/main.yml → src/main/deploy/example.txt
- `WPILib BSD License` --conceptually_related_to--> `OpModeRobot and annotated OpModes`  [INFERRED]
  WPILib-License.md → docs/superpowers/specs/2026-11-28-wpilib-2027-migration-design.md
- `SwerveBase-CTRE Project` --references--> `CI Workflow (main.yml)`  [EXTRACTED]
  README.md → .github/workflows/main.yml

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **CI Pipeline** — _github_workflows_main_ci_workflow, _github_workflows_main_spotless_job, _github_workflows_main_build_job, _github_workflows_main_wpilib_roborio_cross_container [EXTRACTED 1.00]
- **Components converting to Center/Red frame** — field_frame_center_red, vision_pose_estimator, swerve_subsystem, choreo_v3_auto_runner [EXTRACTED 1.00]
- **Core pieces of the Commands v3 / OpModeRobot migration** — commands_v3, opmoderobot, choreo_v3_auto_runner, swerve_subsystem, field_frame_center_red [INFERRED 0.85]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Commands v3 coroutine rules** — agents_commands_v3_rules, agents_cooperative_yielding, agents_no_blocking_io, agents_cleanup_rule [INFERRED 0.75]

## Communities (30 total, 21 thin omitted)

### Community 0 - "CTRE Devices & Fault Tests"
Cohesion: 0.07
Nodes (11): FaultLogger, FaultReporter, Fault, FaultsTable, FaultType, ERROR, INFO, WARNING (+3 more)

### Community 1 - "Vision Estimator & Tests"
Cohesion: 0.07
Nodes (5): FieldConstants, VisionPoseEstimate, VisionPoseEstimator, VisionPoseEstimatorConstants, VisionPoseEstimatorTest

### Community 2 - "Robot & OpModeRobot Setup"
Cohesion: 0.05
Nodes (4): AutosTest, CommandOpModeTest, CommandOpMode, RobotTest

### Community 5 - "OpModes & Controller"
Cohesion: 0.09
Nodes (14): Autos, AutoOpModes, Example, CalculateMOI, CalculateMotorMaxSpeedAndTorque, ClearFaults, ResetPose, SelfCheck (+6 more)

### Community 7 - "AdvancedMechanism & Faults"
Cohesion: 0.10
Nodes (3): AdvancedMechanism, AdvancedMechanismTest, TestImpl

### Community 8 - "Agent Directory Map"
Cohesion: 0.09
Nodes (14): Architecture and Directory Map, commands directory, deploy directory, frc lib directory, generated directory, graphify-out directory, mechanisms directory, test directory (+6 more)

### Community 11 - "Agent v3 & Safety Rules"
Cohesion: 0.09
Nodes (17): Build and Verification Commands, CTRE Motor Software and Hardware, gradlew build, gradlew deploy, gradlew test, Project Overview, gradlew spotlessApply, SystemCore Controller (+9 more)

### Community 13 - "CI & Feature Docs"
Cohesion: 0.11
Nodes (16): build Job (gradlew build), CI Workflow (main.yml), spotless Job (gradlew spotlessCheck), wpilib/roborio-cross-ubuntu:2025-24.04 Container, AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging) (+8 more)

### Community 19 - "2027 Logging Design"
Cohesion: 0.50
Nodes (3): FMS file-only telemetry backend switch, Tunable pose PID gains (HolonomicController), FaultLogger publishing via WPILib Alert

## Ambiguous Edges - Review These
- `Project Overview` → `Vendor Libraries (placeholder list)`  [AMBIGUOUS]
  AGENTS.md · relation: references

## Knowledge Gaps
- **31 isolated node(s):** `ERROR`, `INFO`, `WARNING`, `Tunable pose PID gains (HolonomicController)`, `FMS file-only telemetry backend switch` (+26 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 151 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **21 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve Drive Requests` to `CTRE Devices & Fault Tests`, `Vision Estimator & Tests`, `Robot & OpModeRobot Setup`, `Swerve Module Physics`, `Holonomic Path Control`, `OpModes & Controller`, `Tuner Module Configs`, `AdvancedMechanism & Faults`, `Choreo Autos & Field Frame`, `Input Streams & Filters`, `Test Utilities & Defense`, `Swerve v3 Commands`, `Lifecycle Overrides`, `Swerve Pose & Heading`, `Mechanism Interface`?**
  _High betweenness centrality (0.153) - this node is a cross-community bridge._
- **What connects `ERROR`, `INFO`, `WARNING` to the rest of the system?**
  _31 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `CTRE Devices & Fault Tests` be split into smaller, more focused modules?**
  _Cohesion score 0.06649616368286446 - nodes in this community are weakly interconnected._
- **Why does `Robot` connect `OpModes & Controller` to `Vision Estimator & Tests`, `Robot & OpModeRobot Setup`, `Swerve Module Physics`, `Holonomic Path Control`, `Choreo Autos & Field Frame`, `Swerve Drive Requests`, `Swerve v3 Commands`, `Lifecycle Overrides`?**
  _High betweenness centrality (0.079) - this node is a cross-community bridge._
- **Should `Vision Estimator & Tests` be split into smaller, more focused modules?**
  _Cohesion score 0.07161125319693094 - nodes in this community are weakly interconnected._
- **Why does `FaultLogger` connect `CTRE Devices & Fault Tests` to `Vision Estimator & Tests`, `CI & Feature Docs`, `Choreo Autos & Field Frame`?**
  _High betweenness centrality (0.058) - this node is a cross-community bridge._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Project Overview` and `Vendor Libraries (placeholder list)`?**
  _Edge tagged AMBIGUOUS (relation: references) - confidence is low._