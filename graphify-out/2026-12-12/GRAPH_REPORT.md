# Graph Report - SwerveBase-CTRE-2027  (2026-12-12)

## Corpus Check
- 26 files · ~42,231 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 954 nodes · 2308 edges · 61 communities (27 shown, 34 thin omitted)
- Extraction: 87% EXTRACTED · 13% INFERRED · 0% AMBIGUOUS · INFERRED: 296 edges (avg confidence: 0.89)
- Token cost: 253,071 input · 0 output

## Community Hubs (Navigation)
- Field Frame & Auto Following
- Tuner Constants & Swerve Tuning
- Constants & Vision Config
- Robot Unit Tests
- Holonomic & PID Controllers
- Mechanism Tuning Guide
- Limelight NetworkTables Access
- Robot & SysId Commands
- AdvancedMechanism & Faults Table
- Input Streams & Filters
- Swerve Requests & CTRE Controls
- Utility & SysId OpModes
- Vision Imports & Field Constants
- Swerve Mechanism Core
- CTRE Utils & Device Checks
- AdvancedMechanism Tests
- Vision Estimator Tests
- Fault Logger
- Vision Pose Estimator
- Agent Rules & Docs Index
- Teleop Drive OpModes
- SysId Test Helper
- Periodic Loop & Docs Map
- Project README Features
- Limelight Pose Estimates
- Swerve Characterization Docs
- Choreo Autos & Swerve Notes
- Driver Bindings & Commands
- Limelight Camera
- Swerve Drive Control Loops
- Overview & Build Docs
- Limelight Raw Targets
- Auto Design Decisions
- Field Coordinates & Simulation
- Vision Heading Gate
- Coroutine Command Patterns
- Command Test Utilities
- Commands v3 Guide
- CommandOpMode Lifecycle
- Vision Estimate Processing
- HDR Pipeline Switching
- Robot Loop Guide
- Auto OpModes
- SystemCore Onboard IMU
- Robot Main Entry
- Fault Reporter Interface
- Limelight IMU Data
- Superstructure Stub
- Deploy Directory

## God Nodes (most connected - your core abstractions)
1. `LimelightHelpers` - 106 edges
2. `Swerve` - 85 edges
3. `Robot` - 47 edges
4. `TunerConstants` - 30 edges
5. `VisionPoseEstimator` - 27 edges
6. `VisionPoseEstimatorTest` - 26 edges
7. `Fault` - 26 edges
8. `FaultLogger` - 24 edges
9. `HolonomicController` - 23 edges
10. `SwerveConstants` - 23 edges

## Surprising Connections (you probably didn't know these)
- `Field coordinates (Center/Red)` --references--> `FieldConstants`  [INFERRED]
  docs/guides/overview.md → src/main/java/frc/robot/Constants.java
- `5. Slip current and autos` --references--> `SwerveConstants`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/Constants.java
- `OpModeRobot (replaces TimedRobot)` --references--> `Robot`  [INFERRED]
  docs/guides/robot-loop-and-opmodes.md → src/main/java/frc/robot/Robot.java
- `Slip current and pose PID tunables` --references--> `HolonomicController`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/utils/HolonomicController.java
- `BLine branch (BLine-Lib 2027 replaces Choreo on bline only)` --references--> `Autos`  [INFERRED]
  docs/superpowers/specs/2026-12-12-swerve-notes-design.md → src/main/java/frc/robot/commands/Autos.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Blue-corner to Center/Red frame conversion pipeline** — docs_guides_overview_fieldframe, docs_guides_autos_choreo_autos_followtrajectory, docs_guides_vision_photonvision_visionposeestimator, docs_guides_robot_loop_and_opmodes_field_centric_driving [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Commands v3 core model (Mechanism, coroutine, OpMode, scope, robotPeriodic)** — docs_guides_commands_v3_mechanism, docs_guides_commands_v3_coroutine, docs_guides_robot_loop_and_opmodes_opmode, docs_guides_robot_loop_and_opmodes_binding_scope, docs_guides_robot_loop_and_opmodes_robotperiodic [EXTRACTED 1.00]
- **Vision estimate to odometry fusion flow** — docs_guides_vision_photonvision_estimate_strategy, docs_guides_vision_photonvision_rejection_filters, docs_guides_vision_photonvision_std_dev_scaling, docs_guides_vision_photonvision_vision_heading_gate, docs_guides_vision_photonvision_addvisionmeasurement [EXTRACTED 1.00]
- **Ordered swerve tuning pipeline (each step depends on the previous)** — docs_tuning_swerve_tuner_x_generator, docs_tuning_swerve_wheel_radius_characterization, docs_tuning_swerve_sysid_routines, docs_tuning_swerve_chassis_moi, docs_tuning_swerve_pose_pid_slip_current [EXTRACTED 1.00]

## Communities (61 total, 34 thin omitted)

### Community 0 - "Field Frame & Auto Following"
Cohesion: 0.08
Nodes (5): How an auto runs, Autos, FieldFrame, AutosTest, FieldFrameTest

### Community 1 - "Tuner Constants & Swerve Tuning"
Cohesion: 0.05
Nodes (12): 1. Phoenix Tuner X swerve generator, 2. Wheel radius characterization, 3. SysId, 4. Chassis MOI and Choreo limits, 5. Slip current and autos, Getting the data into SysId, Reading the results, Running (+4 more)

### Community 2 - "Constants & Vision Config"
Cohesion: 0.08
Nodes (19): Adding a camera, Filters, How an estimate is made, Known issues / TODOs, LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2), Logging, Estimate rejection filters (ambiguity, field bounds, max tag distance), Setup (+11 more)

### Community 5 - "Mechanism Tuning Guide"
Cohesion: 0.07
Nodes (33): AdvancedMechanism (faults and self-check base), Mechanism interface (replaces Subsystem), One command per mechanism (withPriority interrupts), whenExited cleanup (runs on cancel or disable), DogLog / Epilogue logging and tunables, FaultLogger and AdvancedMechanism faults (WPILib Alerts), Disabled behavior (requiring commands canceled, noRequirements keep running), Arm / wrist (+25 more)

### Community 8 - "AdvancedMechanism & Faults Table"
Cohesion: 0.11
Nodes (7): FaultsTable, FaultType, ERROR, INFO, WARNING, AdvancedMechanism, SelfChecked

### Community 11 - "Utility & SysId OpModes"
Cohesion: 0.20
Nodes (20): RotationForwardDynamic, RotationForwardQuasistatic, RotationReverseDynamic, RotationReverseQuasistatic, SteerForwardDynamic, SteerForwardQuasistatic, SteerReverseDynamic, SteerReverseQuasistatic (+12 more)

### Community 18 - "Fault Logger"
Cohesion: 0.28
Nodes (3): FaultLogger, Fault, FaultLoggerTest

### Community 19 - "Vision Pose Estimator"
Cohesion: 0.20
Nodes (4): Utils.fpgaToCurrentTime removed (local shortcut replacement), VisionPoseEstimator (filters and std devs), VisionPoseEstimator, VisionPoseEstimatorConstants

### Community 20 - "Agent Rules & Docs Index"
Cohesion: 0.14
Nodes (8): AGENTS.md (agent rules), Architecture and directory map, CLAUDE.md (points to AGENTS.md), addPeriodic callbacks (FaultLogger.update, Epilogue), Binding and default command scope (global/OpMode/command), Doc target versions (WPILib 2027.0.0-alpha-8, Phoenix 6 26.70.0-alpha-2, ChoreoLib, DogLog, PhotonLib dev), WPILib 2027 migration implementation plan, WPILib 2027 migration design spec

### Community 21 - "Teleop Drive OpModes"
Cohesion: 0.16
Nodes (8): OpMode (@Teleop/@Autonomous/@Utility), OpMode lifecycle (construct on select, start, periodic, end), OpModeRobot (replaces TimedRobot), Comp Drive / Testing Drive teleop speed caps, Two teleop OpModes (Comp Drive, Testing Drive) and grouped SysId OpModes, CompDrive, TeleopOpModes, TestingDrive

### Community 22 - "SysId Test Helper"
Cohesion: 0.16
Nodes (7): SysId.test helper (four tests, optional stop conditions), SysId, Test, FORWARD_DYNAMIC, FORWARD_QUASISTATIC, REVERSE_DYNAMIC, REVERSE_QUASISTATIC

### Community 23 - "Periodic Loop & Docs Map"
Cohesion: 0.14
Nodes (12): v2 to v3 cheat sheet, WPILib Commands v3 docs and v2 migration guide, Project layout, Field-centric driving, robotPeriodic loop (mechanism periodic + Scheduler.run), Estimate strategy (coprocessor multi-tag, else single-tag + gyro trig), Design records, SwerveBase-CTRE Docs (+4 more)

### Community 24 - "Project README Features"
Cohesion: 0.14
Nodes (12): AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging), Epilogue (data logging), Photon Vision, SignalLogger (device logging), SwerveBase-CTRE Project (+4 more)

### Community 27 - "Swerve Characterization Docs"
Cohesion: 0.20
Nodes (10): Utility OpModes (Self Check, Clear Faults, Reset Pose, characterization, SysId), Phoenix Tuner X Log Extractor (hoot to WPILOG), SysId workflow (routine, hoot log, Tuner X convert, analyze), Chassis MOI calculation and Choreo limits, Pigeon 3.0 swap checklist (mount calibration, CCW+, 10-turn drift), Steer gains in volts (azimuth rotations), Swerve SysId routines (Translation/Steer/Rotation), Phoenix Tuner X swerve project generator (+2 more)

### Community 29 - "Choreo Autos & Swerve Notes"
Cohesion: 0.15
Nodes (11): Adding an auto, Autos with Choreo, Making a path, Not supported yet, Picking autos, Troubleshooting, Versions, BLine (+3 more)

### Community 30 - "Driver Bindings & Commands"
Cohesion: 0.26
Nodes (4): Driver bindings (X brake, A field-centric toggle, Y reset heading), Defense mode removed (code, constants, dpad-up binding, test), Robot updates, CommandOpMode

### Community 31 - "Limelight Camera"
Cohesion: 0.29
Nodes (3): LimelightCamera, LimelightCameraConstants, LimelightCameraTest

### Community 32 - "Swerve Drive Control Loops"
Cohesion: 0.24
Nodes (3): CTRE addVisionMeasurement fusion, CTRE Phoenix 6, Drive gains in amps (TorqueCurrentFOC, rotor rotations)

### Community 33 - "Overview & Build Docs"
Cohesion: 0.17
Nodes (9): Build and checks, Field coordinates (Center/Red), How the pieces connect, Logging and live values, Overview, Running in simulation, CI workflow (spotless + build), build CI job (gradlew build, Java 25) (+1 more)

### Community 36 - "Auto Design Decisions"
Cohesion: 0.22
Nodes (6): AutoOpModes (DS OpMode list is the auto chooser), Autos.followTrajectory, HolonomicController (pose correction), Robot (OpModeRobot), Swerve mechanism, Plan review focus (red auto, disable mid-auto, vision frame, FMS, fault clear)

### Community 37 - "Field Coordinates & Simulation"
Cohesion: 0.25
Nodes (9): Choreo 2027 alpha 3 (2026-format blue-corner paths), Center/Red field coordinate frame, Constants (field, vision, gains), FieldFrame (blue-corner to Center/Red converter), Running in simulation workflow, Field-centric driving with alliance operator-forward, Blue-corner coprocessor layout converted to Center/Red frame, PhotonVision VisionSystemSim (+1 more)

### Community 40 - "Coroutine Command Patterns"
Cohesion: 0.25
Nodes (3): Coroutine commands (yield/wait/await/fork/park), Fork-and-wait instead of until() for hard stops, Verified 2027 API facts

### Community 41 - "Command Test Utilities"
Cohesion: 0.39
Nodes (4): Testing commands, UnitTestingUtil (scheduler test helpers), UnitTestingUtil, CommandOpMode

### Community 43 - "Commands v3 Guide"
Cohesion: 0.29
Nodes (6): Commands v3, Mechanisms (was Subsystem), Sequences and cleanup, Stopping on a condition, Triggers and default commands, Writing a command

### Community 44 - "CommandOpMode Lifecycle"
Cohesion: 0.48
Nodes (3): CommandOpMode, Lifecycle, OpModes

### Community 46 - "HDR Pipeline Switching"
Cohesion: 0.47
Nodes (3): HDR sun/shade pipeline switching, Team 1156 'Blinded by the sun' Chief Delphi thread, Per-camera HDR tunable (default off, 250 ms alternation)

### Community 48 - "Robot Loop Guide"
Cohesion: 0.40
Nodes (5): Bindings and default commands, Driver bindings, Enabled vs disabled, Robot loop and OpModes, The loop: where periodic code goes

## Ambiguous Edges - Review These
- `R2025 season robot (reference gains and ratios)` → `Elevator drum-rotation and cascade-stage conversion`  [AMBIGUOUS]
  docs/tuning/mechanisms.md · relation: conceptually_related_to

## Knowledge Gaps
- **28 isolated node(s):** `FIRST and WPILib Contributors`, `ERROR`, `INFO`, `WARNING`, `AprilTag Vision Processing` (+23 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 189 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **34 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve Mechanism Core` to `Field Frame & Auto Following`, `Tuner Constants & Swerve Tuning`, `Constants & Vision Config`, `Holonomic & PID Controllers`, `Mechanism Tuning Guide`, `Robot & SysId Commands`, `Input Streams & Filters`, `Swerve Requests & CTRE Controls`, `Limelight 3D Pose Getters`, `CTRE Utils & Device Checks`, `Vision Pose Estimator`, `Teleop Drive OpModes`, `SysId Test Helper`, `Periodic Loop & Docs Map`, `Swerve Characterization Docs`, `Vision Sim Test Fixtures`, `Driver Bindings & Commands`, `Limelight Camera`, `Swerve Drive Control Loops`, `Self-Check Lifecycle`, `Vision Heading Gate`, `Coroutine Command Patterns`, `Vision Estimate Processing`, `SystemCore Onboard IMU`?**
  _High betweenness centrality (0.173) - this node is a cross-community bridge._
- **Are the 3 inferred relationships involving `LimelightHelpers` (e.g. with `LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2)` and `Optional Limelights feeding the same estimate lists as Photon cameras`) actually correct?**
  _`LimelightHelpers` has 3 INFERRED edges - model-reasoned connections that need verification._
- **What connects `FIRST and WPILib Contributors`, `ERROR`, `INFO` to the rest of the system?**
  _28 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Field Frame & Auto Following` be split into smaller, more focused modules?**
  _Cohesion score 0.08333333333333333 - nodes in this community are weakly interconnected._
- **Why does `LimelightHelpers` connect `Limelight NetworkTables Access` to `Field Frame & Auto Following`, `Constants & Vision Config`, `Limelight Raw Targets`, `Limelight Config Setters`, `Vision Imports & Field Constants`, `Limelight 3D Pose Getters`, `Limelight String Getters`, `Limelight Target Counts`, `Limelight IMU Data`, `Limelight Pose Estimates`, `Limelight NetworkTables Entries`?**
  _High betweenness centrality (0.161) - this node is a cross-community bridge._
- **Are the 2 inferred relationships involving `Robot` (e.g. with `OpMode lifecycle (construct on select, start, periodic, end)` and `OpModeRobot (replaces TimedRobot)`) actually correct?**
  _`Robot` has 2 INFERRED edges - model-reasoned connections that need verification._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `R2025 season robot (reference gains and ratios)` and `Elevator drum-rotation and cascade-stage conversion`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._