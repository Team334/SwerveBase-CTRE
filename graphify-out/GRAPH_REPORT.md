# Graph Report - SwerveBase-CTRE-2027  (2026-12-13)

## Corpus Check
- 23 files · ~62,903 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 1264 nodes · 3499 edges · 74 communities (59 shown, 15 thin omitted)
- Extraction: 80% EXTRACTED · 20% INFERRED · 0% AMBIGUOUS · INFERRED: 683 edges (avg confidence: 0.89)
- Token cost: 759,860 input · 0 output

## Community Hubs (Navigation)
- Docs Hub & Cross-Links
- Vision Tests & Heading Gate
- Utility & SysId OpModes
- InputStream & Java Lambdas
- Limelight Camera Integration
- AdvancedMechanism & Tests
- Package Imports & org.wpilib Move
- Test Fixtures & JUnit Imports
- 2026-to-2027 Migration Cheat Sheet
- Field Origin & Coordinate Frames
- Swerve Mechanism Core
- Robot Entry & DogLog Setup
- Constants & Unit Types
- Teleop OpModes
- Tuner Constants & Sim Thread
- Mechanism & SelfChecked Interfaces
- Estimator Imports & Units
- Vendordep Versions
- Choreo Trajectory Following
- CommandOpMode & Robot Loop
- Pose Solving Strategies
- Unit Testing Utilities
- Vision Latency & Timestamps
- Faults Table Tests
- AprilTag Estimate Filtering
- Loop Timing & Periodic
- Phoenix 6 Config Application
- Holonomic Controller
- SystemCore Onboard IMU
- Team Workflow & PR Rules
- Java Basics for FRC
- CTRE Swerve Requests
- Robot Test Harness
- FaultLogger & Status Signals
- CTRE Device Fault Checks
- Project README Features
- PhotonVision Camera Setup
- Vision HDR & Debug Logging
- Computer Setup & WPILib Install
- Filtered PID Controller
- CTRE Devices & CTREUtil
- Feedforward & PID Gains
- Build, CI & Formatting
- Git Basics
- Mechanism Tuning Guide
- Vendordeps Guide
- Agent & Coding Rules
- Swerve Closed-Loop Gains
- CTRE SwerveDrivetrain API
- Docs Site Build (Zensical)
- Swerve Notes & Pigeon 3
- Phoenix Tuner X
- Project Layout Overview
- Vision Pose Estimator
- Deploy & Offline Builds
- Simulation Debugging
- Docs Index & Design Records
- CAN Ports & Power Distribution
- Swerve Tuning Guide
- Gradle Wrapper & Java
- Everyday Git Commands
- Autos with Choreo Guide
- Version Matching Rules
- Git Safety Rules
- CTRE CAN Bus & CANivore
- Driver Bindings
- Coroutine Command Patterns
- Field-Centric Alliance Driving
- Tunables & NetworkTables
- Robot Main Entry

## God Nodes (most connected - your core abstractions)
1. `Swerve` - 106 edges
2. `TunerConstants` - 50 edges
3. `FaultLogger` - 46 edges
4. `Robot` - 36 edges
5. `VisionPoseEstimator` - 33 edges
6. `LimelightCamera` - 30 edges
7. `VisionPoseEstimatorTest` - 29 edges
8. `SwerveConstants` - 26 edges
9. `Fault` - 26 edges
10. `HolonomicController` - 26 edges

## Surprising Connections (you probably didn't know these)
- `switch` --references--> `FaultLogger`  [INFERRED]
  docs/java/basics.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Field coordinates (Center/Red)` --references--> `FieldConstants`  [INFERRED]
  docs/guides/overview.md → src/main/java/frc/robot/Constants.java
- `Adding a camera` --references--> `VisionConstants`  [INFERRED]
  docs/guides/vision-photonvision.md → src/main/java/frc/robot/Constants.java
- `5. Slip current and autos` --references--> `SwerveConstants`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/Constants.java
- `Chassis MOI calculation and Choreo limits` --references--> `SwerveConstants`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/Constants.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Ordered swerve tuning pipeline (each step depends on the previous)** — docs_tuning_swerve_tuner_x_generator, docs_tuning_swerve_wheel_radius_characterization, docs_tuning_swerve_sysid_routines, docs_tuning_swerve_drive_gains_amps, docs_tuning_swerve_chassis_moi, docs_tuning_swerve_pose_pid_slip_current [EXTRACTED 1.00]
- **Commands v3 core model (Mechanism, coroutine, OpMode, scope, robotPeriodic)** — docs_guides_commands_v3_mechanism, docs_guides_commands_v3_coroutine, docs_guides_robot_loop_and_opmodes_opmode, docs_guides_robot_loop_and_opmodes_binding_scope, docs_guides_robot_loop_and_opmodes_robotperiodic [EXTRACTED 1.00]
- **Docs publishing pipeline (pinned Zensical, strict build, GitHub Pages)** — requirements_docs, docs_start_building_these_docs_zensical, docs_start_building_these_docs_strict_build, github_workflows_docs_deploy_job, docs_start_building_these_docs_github_pages_site [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Beginner docs learning path (setup, Java, git, SystemCore, OpModes, Commands v3, codebase)** — docs_start_setup, docs_java_basics, docs_java_classes_and_objects, docs_java_lambdas_and_generics, docs_git_basics, docs_git_team_workflow, docs_systemcore_overview, docs_guides_robot_loop_and_opmodes, docs_guides_commands_v3, docs_guides_overview [EXTRACTED 1.00]
- **Blue-wall vs Center/Red frame handling (converted vision inputs, unconverted Choreo paths)** — docs_guides_overview_center_red_frame, docs_vision_apriltags_blue_wall_frame, docs_guides_overview_blue_wall_inputs, src_main_java_frc_robot_constants_fieldconstants, org_wpilib_fields_field, docs_guides_vision_photonvision_coprocessor_frame_conversion, docs_guides_vision_photonvision_limelight_frame_conversion, docs_guides_vision_photonvision_limelightcamera, docs_guides_autos_choreo_center_origin_todo [INFERRED 0.85]
- **Vision estimate to odometry fusion flow** — docs_guides_vision_photonvision_visionposeestimator, docs_guides_vision_photonvision_estimate_strategy, docs_guides_vision_photonvision_rejection_filters, docs_guides_vision_photonvision_std_dev_scaling, docs_guides_vision_photonvision_vision_heading_gate, docs_vision_apriltags_latency_compensation, docs_guides_vision_photonvision_addvisionmeasurement [INFERRED 0.95]
- **Pose estimate methods by tag count (multi-tag PnP, trig-solve PnP, MegaTag1, MegaTag2)** — docs_vision_apriltags_multi_tag_coprocessor, docs_vision_apriltags_pnp_distance_trig_solve, docs_vision_apriltags_megatag1, docs_vision_apriltags_megatag2 [EXTRACTED 1.00]
- **CTRE swerve class chain (SwerveDrivetrain -> TunerSwerveDrivetrain -> Swerve via createDrivetrain)** — swervedrivetrain, src_main_java_frc_robot_generated_tunerconstants_tunerswervedrivetrain, src_main_java_frc_robot_mechanisms_swerve_swerve, src_main_java_frc_robot_generated_tunerconstants_tunerconstants_createdrivetrain [EXTRACTED 1.00]
- **Vendordeps committed on wpilib-2027 (Phoenix 6, PhotonLib, LimelightLib 2, ChoreoLib, DogLog, Commands v3, AprilTag, CameraServer)** — docs_vendordeps_phoenix6_vendordep, docs_vendordeps_photonlib_vendordep, docs_vendordeps_limelightlib_vendordep, docs_vendordeps_choreolib_vendordep, docs_vendordeps_doglog_vendordep, docs_vendordeps_commandsv3_vendordep, docs_vendordeps_wpilib_bundled_vendordeps [EXTRACTED 1.00]
- **Robot logging stack (loggers to .wpilog/.hoot, viewed in AdvantageScope)** — doglog, epilogue, datalogmanager, signallogger, docs_logging_and_debugging_wpilog, docs_logging_and_debugging_hoot_file, docs_logging_and_debugging_advantagescope [EXTRACTED 1.00]
- **What changes when the FMS is attached (file-only DogLog, frozen fault alerts, tunables still live)** — docs_logging_and_debugging_fms_file_only_switch, docs_logging_and_debugging_fault_pipeline, docs_logging_and_debugging_tunables_live_in_matches, src_main_java_frc_robot_robot_robot_robotperiodic, src_test_java_frc_robot_robottest_robottest_fmsfileonlyswitchesonce [INFERRED 0.85]
- **Vision heading gate (multi-tag, disabled or nearly still, per estimate)** — docs_superpowers_specs_2026_12_12_swerve_notes_design_heading_gate_decision, src_main_java_frc_robot_mechanisms_swerve_swerve_visionmaycorrectheading, src_main_java_frc_robot_mechanisms_swerve_swerve_isnearlystill, src_test_java_frc_robot_mechanisms_swerveheadinggatetest_swerveheadinggatetest [INFERRED 0.85]

## Communities (74 total, 15 thin omitted)

### Community 0 - "Docs Hub & Cross-Links"
Cohesion: 0.08
Nodes (39): Control request objects (DutyCycleOut, VoltageOut, Velocity/Position, Motion Magic, TorqueCurrentFOC), Control requests, CTRE Phoenix 6, Drive gains at 0 until kS and kP are hand-tuned (auto, Drive To and drive-facing don't move yet), Phoenix Pro and FOC, Phoenix Pro features (FOC, TorqueCurrentFOC, fused/synced CANcoder, time-synced signals), Signal logging (hoot files), SignalLogger .hoot logging (USB drive logs folder or /home/systemcore/logs) (+31 more)

### Community 1 - "Vision Tests & Heading Gate"
Cohesion: 0.09
Nodes (11): PhotonVision camera names must match VisionConstants, IGNORED_STD_DEV theta when the heading gate fails (Pigeon alone sets heading), Estimate rejection filters (ambiguity, field bounds, max tag distance), Std devs scaled by distance squared and per-camera scalers, Test cameras front-cam and back-cam (made-up positions for vision sim), VisionConstants (cameras, thresholds), 6. Run the tests, Unit tests with JUnit 5 (./gradlew test, --tests for one class) (+3 more)

### Community 2 - "Utility & SysId OpModes"
Cohesion: 0.09
Nodes (24): AutoOpModes (DS OpMode list is the auto chooser), Selectable (Tunables) replaces SendableChooser, Utility OpModes (Self Check, Clear Faults, Reset Pose, characterization, SysId), Self Check and Clear Faults utility OpModes, Chassis MOI calculation and Choreo limits, Wheel Radius Characterization OpMode, AutoOpModes, Example (+16 more)

### Community 3 - "InputStream & Java Lambdas"
Cohesion: 0.05
Nodes (24): null and Optional, Capturing variables, Collections, Functional interfaces we use, InputStream lazy chaining (deadband, negate, signedPow), Lambdas, Lambdas, generics and collections, Lambdas in commands (+16 more)

### Community 4 - "Limelight Camera Integration"
Cohesion: 0.10
Nodes (19): Limelight frames flagged broken are skipped (stale, missing pose, decode error, no timestamp), Unplugged Limelight (isConnected false) reports a FaultLogger error, LimelightLib API docs (docs.limelightvision.io), Limelight MegaTag1 (MT1_WPIBLUE) with 2+ fielded tags, else MegaTag2 (MT2_WPIBLUE), Limelight readResultsQueue (every frame since the last loop), LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2), LimelightLib 2 vendordep (LimelightLib-alpha7.json, com.limelightvision.Limelight), Optional Limelights feeding the same estimate lists as Photon cameras (+11 more)

### Community 5 - "AdvancedMechanism & Tests"
Cohesion: 0.14
Nodes (7): FaultLogger and AdvancedMechanism faults (WPILib Alerts), Logging and live values, AutoCloseable resources released in tests (UnitTestingUtil.reset), Active Faults and Total Faults alert groups (ERROR HIGH, WARNING MEDIUM, INFO LOW), FaultsTable, AdvancedMechanism, AdvancedMechanismTest

### Community 8 - "2026-to-2027 Migration Cheat Sheet"
Cohesion: 0.11
Nodes (18): Commands v3, Mechanisms (was Subsystem), Sequences and cleanup, Stopping on a condition, Triggers and default commands, v2 to v3 cheat sheet, Writing a command, Binding and default command scope (global/OpMode/command) (+10 more)

### Community 9 - "Field Origin & Coordinate Frames"
Cohesion: 0.19
Nodes (17): Choreo PR #1514 (alpha-3 keeps 2026 path format, blue-corner origin), Choreo 2027 alpha 3 (2026-format blue-corner paths), Blue-wall frame inputs (Limelight MT1/MT2_WPIBLUE poses, Choreo alpha-3 paths), Center/Red field coordinate frame, Limelight blue-wall pose conversion (relativeTo(origin), heading out plus origin rotation), Field class with setOrigin (repo uses the Center/Red origin), Fields and the field origin, Blue-wall field frame (field JSON, PhotonVision layout, Limelight wpiblue, Choreo paths) (+9 more)

### Community 10 - "Swerve Mechanism Core"
Cohesion: 0.13
Nodes (3): Speeds renamed velocities (ChassisVelocities, SwerveModuleVelocity, toFieldRelative), Swerve, WheelRadiusCharacterizationState

### Community 11 - "Robot Entry & DogLog Setup"
Cohesion: 0.15
Nodes (14): DogLog / Epilogue logging and tunables, Robot (OpModeRobot), addPeriodic callbacks (FaultLogger.update, Epilogue), OpMode lifecycle (construct on select, start, periodic, end), OpModeRobot (replaces TimedRobot), DogLog options in Robot constructor (captureDs, logExtras, captureConsole, ntTunables, setPdh), Epilogue, Epilogue opt-in logging updated by hand via addPeriodic (+6 more)

### Community 12 - "Constants & Unit Types"
Cohesion: 0.17
Nodes (5): Constants (field, vision, gains), Constants, MotorConstants, SwerveConstants, VisionConstants

### Community 13 - "Teleop OpModes"
Cohesion: 0.21
Nodes (11): OpMode (@Teleop/@Autonomous/@Utility), OpMode names limited to 32 characters, Comp Drive / Testing Drive teleop speed caps, Annotations, 10. Run the code on the robot, FIRST Driver Station (separate 2027 download), Two teleop OpModes (Comp Drive, Testing Drive) and grouped SysId OpModes, TimedRobot to OpModeRobot migration (robotInit gone, Test becomes Utility) (+3 more)

### Community 14 - "Tuner Constants & Sim Thread"
Cohesion: 0.11
Nodes (6): Simulation, 200 Hz simulation Notifier running updateSimState, Configs, Device list, Swerve CAN ID map (drive 1/3/5/7, steer 2/4/6/8, CANcoders 1-4, Pigeon 1), TunerConstants

### Community 15 - "Mechanism & SelfChecked Interfaces"
Cohesion: 0.12
Nodes (18): AdvancedMechanism (faults and self-check base), Mechanism interface (replaces Subsystem), One command per mechanism (withPriority interrupts), Swerve mechanism, Abstract classes, Classes and objects, Classes, objects, fields, constructors, Enums (+10 more)

### Community 17 - "Vendordep Versions"
Cohesion: 0.16
Nodes (16): Choreo event markers not supported, Versions, DogLog, Pre-release versions checked (WPILib 2027.0.0-alpha-8, DogLog 2027.4.0, Phoenix 6 26.70.0-alpha-2, AdvantageScope v27.0.0-alpha-6), Timing a block of code, BLine, BLine branch (BLine-Lib 2027 replaces Choreo on bline only), AprilTag, CameraServer and both command libraries are vendordeps (+8 more)

### Community 18 - "Choreo Trajectory Following"
Cohesion: 0.18
Nodes (11): Auto/Current Trajectory log keys (path, name, duration, is active), Autos.followTrajectory, How an auto runs, Trajectory loaded at OpMode selection (command build time), Missing or empty trajectory fault command (instead of crashing), Multi-step autos composed in a Command.noRequirements coroutine (co.await), Red alliance flip by Choreo (half turn about the field center), Split trajectories loaded but not stepped through automatically (+3 more)

### Community 19 - "CommandOpMode & Robot Loop"
Cohesion: 0.15
Nodes (11): Bindings and default commands, CommandOpMode, Driver bindings, Enabled vs disabled, Field-centric driving, Lifecycle, OpModes, Robot loop and OpModes (+3 more)

### Community 20 - "Pose Solving Strategies"
Cohesion: 0.20
Nodes (13): Estimate strategy (coprocessor multi-tag, else single-tag + gyro trig), Frames using a tag missing from the field layout are skipped, VisionConstants.ambiguityThreshold (0.2), fiducialIDsUsed filter (team 340 multi-tag bug), Gyro heading history fed per frame (addHeadingData with Swerve::getHeadingAtTime), MULTI_TAG_PNP_ON_COPROCESSOR (2+ tags, single solution), One tag plus the gyro: `PNP_DISTANCE_TRIG_SOLVE`, One tag: PnP and the ambiguity problem (+5 more)

### Community 21 - "Unit Testing Utilities"
Cohesion: 0.17
Nodes (4): Testing commands, UnitTestingUtil (scheduler test helpers), UnitTestingUtil, TestImpl

### Community 22 - "Vision Latency & Timestamps"
Cohesion: 0.20
Nodes (9): Utils.fpgaToCurrentTime removed (local shortcut replacement), Monotonic clock and nanosecond RobotController time (silent breaking), Time: monotonic, and nanoseconds, Latency and timestamps, Latency-compensated vision fusion (capture timestamps, odometry history), Vision clock agreement (PhotonVision time sync, monotonic time, Phoenix epoch; unverified on SystemCore), PhotonVision Time Sync Server (robot runs the server), WPILib PoseEstimator ('latency-compensated vision measurements') (+1 more)

### Community 23 - "Faults Table Tests"
Cohesion: 0.27
Nodes (3): Unit tests, Fault, FaultLoggerTest

### Community 24 - "AprilTag Estimate Filtering"
Cohesion: 0.17
Nodes (16): AprilTag (printed square with an ID bolted at a known field pose), AprilTag 36h11 family (6.5 in, FRC 2024 and later), AprilTags and pose estimation, Estimate validity checks (ambiguous single tag, off field, floating or sunk, too far), Field bound margins (xBoundMargin, yBoundMargin, zBoundMargin), Filtering bad estimates, VisionPoseEstimator.IGNORED_STD_DEV (999999999 to ignore a measurement component), Kalman-filter-style odometry and vision blending (CTRE default odometry std devs) (+8 more)

### Community 25 - "Loop Timing & Periodic"
Cohesion: 0.20
Nodes (7): WPILib Commands v3 docs and v2 migration guide, robotPeriodic loop (mechanism periodic + Scheduler.run), DogLog.time / timeEnd block timing (seconds), Loop overrun alert (OpModeRobot MEDIUM alert past 20 ms), Loop timing, Loop timing keys (Timing/Robot/Full Loop, robotPeriodic(), Swerve/periodic(), FaultLogger/update(), GC/GCTime, GC/GCCounts), GcStatsCollector

### Community 26 - "Phoenix 6 Config Application"
Cohesion: 0.18
Nodes (8): ParentConfigurator.DefaultTimeoutSeconds (0.100 s wait on apply/refresh), Configs, Device configurator (getConfigurator().apply sends, refresh reads), CTREUtil.attempt (retry blocking config calls up to 5 times, INFO/ERROR fault), SlipCurrent overrides the drive stator limit and peak torque current, Stator vs supply current limits, Why config calls block, and what `CTREUtil.attempt` does, 5. Slip current and autos

### Community 28 - "SystemCore Onboard IMU"
Cohesion: 0.20
Nodes (13): SystemCore onboard IMU logged beside Pigeon (not fused), Networking, OnboardIMU with MountOrientation (FLAT, LANDSCAPE, PORTRAIT), OpModes: how you pick what the robot does, SystemCore, SystemCore robot controller (Limelight-built, Raspberry Pi CM5, RP2350 Smart I/O), SystemCore OS update (.llupdate flashed from robot.local), The onboard IMU (+5 more)

### Community 29 - "Team Workflow & PR Rules"
Cohesion: 0.14
Nodes (10): AI-generated pull requests, Checklist before a pull request, Feature branches, Keeping your branch up to date, Merge (recommended), Pull requests and reviews, Rebase, Resolving merge conflicts (+2 more)

### Community 30 - "Java Basics for FRC"
Cohesion: 0.12
Nodes (14): Arrays, Comments and Javadoc, Files, classes and packages, final and static, if / else, Java basics for FRC, Making decisions, Methods (+6 more)

### Community 31 - "CTRE Swerve Requests"
Cohesion: 0.17
Nodes (6): DriveRequestType (OpenLoopVoltage for teleop, Velocity for autos and Drive To), NativeSwerveRequest (built-in requests run in CTRE native code), SteerRequestType (MotionMagicExpo or Position), Swerve requests (FieldCentric, RobotCentric, ApplyFieldVelocity, SwerveDriveBrake, SysId helpers), The CTRE swerve API, Effectively final lambda capture rule

### Community 33 - "FaultLogger & Status Signals"
Cohesion: 0.23
Nodes (8): Signal update frequency (setUpdateFrequencyForAll, optimizeBusUtilization), StatusSignal refresh vs cached and BaseStatusSignal.refreshAll, Status signals, StatusSignal.waitForUpdate (blocking wait for a new value), static vs instance, Faults and alerts, FaultLogger, FaultReporter

### Community 34 - "CTRE Device Fault Checks"
Cohesion: 0.25
Nodes (4): Fault checks for CTRE devices, FaultLogger CTRE registration (fault signals at 4 Hz, grouped per CAN bus), FaultLogger pipeline (register, 1 Hz poll, Alerts, DogLog.logFault), CTREUtilTest

### Community 35 - "Project README Features"
Cohesion: 0.15
Nodes (12): Season template flow (Use this template, fresh history, fixes copied by hand), Season repos made from the SwerveBase-CTRE template (e.g. R2026), AprilTag Vision Processing, CTRE Swerve Generator, Epilogue (data logging), Photon Vision, SignalLogger (device logging), SwerveBase-CTRE Project (+4 more)

### Community 36 - "PhotonVision Camera Setup"
Cohesion: 0.15
Nodes (14): Adding a camera, Filters, How an estimate is made, Known issues / TODOs, Logging, Setup, Simulation, Vision with PhotonVision (+6 more)

### Community 37 - "Vision HDR & Debug Logging"
Cohesion: 0.21
Nodes (11): HDR sun/shade pipeline switching, Team 1156 'Blinded by the sun' Chief Delphi thread, Vision log keys (Accepted/Rejected Estimates, Detected Tags, Is <camera> Connected, Valid Pose Interval, Requested/Actual Pipeline), Record array-field equality pitfall (VisionPoseEstimate.detectedTags), Records, Generics, Per-camera HDR tunable (default off, 250 ms alternation), Normal/low exposure pipeline alternation for sun glare (team 1156 trick, off by default) (+3 more)

### Community 38 - "Computer Setup & WPILib Install"
Cohesion: 0.23
Nodes (15): 1. Install the WPILib 2027 bundle, 2. Install the FIRST Driver Station, 4. Open the project in WPILib VS Code, 8. Simulate the robot, Bundled tools (Glass, OutlineViewer, SysId, DataLogTool, WPIcal, AdvantageScope v27.0.0-alpha-6, Elastic v2027.0.0-alpha10), Set up your computer, WPILib 2027 supported systems (Windows 11 64-bit, macOS 15+, Ubuntu 26.04 / Debian 13), What you need (+7 more)

### Community 41 - "Feedforward & PID Gains"
Cohesion: 0.18
Nodes (15): Drive (TorqueCurrentFOC) and pose PID gains start at 0, HolonomicController (pose correction), Elevator drum-rotation and cascade-stage conversion, CTRE GravityType (Elevator_Static, Arm_Cosine), Feedforward and PID gains (kS kV kA kG kP kD), Hand tuning kP/kD from SysId feedforward, Motion Magic position control, R2025 season robot (reference gains and ratios) (+7 more)

### Community 42 - "Build, CI & Formatting"
Cohesion: 0.24
Nodes (10): Build and verification commands (gradlew build, test, spotlessApply, deploy), CI: what runs on a pull request, CI problems-report artifact (Gradle problems report uploaded on build failure), Gradle build checks (build runs tests + spotlessCheck, spotlessApply, deploy), WPILib build plugin rejects command loops without a yield, 7. Format the code, Spotless configuration in build.gradle (Google Java Format, Gradle/XML, Markdown and .gitignore, toggleOffOn), CI workflow (spotless + build) (+2 more)

### Community 43 - "Git Basics"
Cohesion: 0.15
Nodes (13): Dangerous, Get the code: clone, Git basics, .gitignore, Good commit messages, Install git and set your name, Safe, Try it (+5 more)

### Community 44 - "Mechanism Tuning Guide"
Cohesion: 0.15
Nodes (13): Arm / wrist, Elevator, Shortcut without SysId, Step 1: write the SysId routine, Step 2: run it and get the log, Step 3: load it in SysId, Step 4: read the results, Step 5: put the gains in and finish by hand (+5 more)

### Community 45 - "Vendordeps Guide"
Cohesion: 0.24
Nodes (13): Adding or updating a vendordep, Anatomy of a vendordep, VS Code WPILib Dependency Manager, From the command line, Gradle vendordep task caveats (check file location, remove old same-uuid copy, avoid --update; unverified), ./gradlew vendordep task (URL or FIRSTLOCAL), GradleRIO wpi.java.vendor hook in build.gradle, In VS Code (Dependency Manager) (+5 more)

### Community 46 - "Agent & Coding Rules"
Cohesion: 0.21
Nodes (7): AGENTS.md (agent rules), Architecture and directory map, CLAUDE.md (points to AGENTS.md), Current limits, Loops, Loops inside robot commands must yield, Access modifiers

### Community 47 - "Swerve Closed-Loop Gains"
Cohesion: 0.26
Nodes (7): Swerve closed-loop setup: drive TorqueCurrentFOC (amps), steer Voltage, RemoteCANcoder feedback, From generator output to `TunerConstants.java`, Chief Delphi thread: Tuning Feedforwards with CTRE FOC (TorqueCurrentFOC) and SysID (Dec 2025), Drive gains in amps, hand-tuned kS then kP (VelocityTorqueCurrentFOC), Steer gains in volts (azimuth rotations), Phoenix Tuner X swerve project generator, TunerConstants (customized generated file)

### Community 49 - "CTRE SwerveDrivetrain API"
Cohesion: 0.21
Nodes (7): Swerve devices created by SwerveDrivetrain from TunerConstants (getModule, getDriveMotor, getPigeon2), Neutral mode, Neutral mode Brake/Coast via configNeutralMode, CTRE SwerveDrivetrain API (250 Hz odometry thread, vision fusion, swerve requests), CTRE addVisionMeasurement fusion, _ignoreVisionEstimates switch (drop all vision estimates), TunerSwerveDrivetrain

### Community 50 - "Docs Site Build (Zensical)"
Cohesion: 0.24
Nodes (11): Adding a page, Building these docs, Check before you commit, GitHub Pages docs site (team334.github.io/SwerveBase-CTRE), One-time setup, Preview while you write, Publishing, Zensical static site generator (zensical.toml nav) (+3 more)

### Community 51 - "Swerve Notes & Pigeon 3"
Cohesion: 0.31
Nodes (9): Pigeon 3.0 uses the Pigeon2 class (no code change, limited Tuner X support), The devices we use, Pigeon 3 Tuner X limits (no configs/plot/Self Test; mount calibration works), CTRE Phoenix 6, Non-goals, Robot updates, Team 334 swerve notes: design (approved 2026-12-12), WPILib 2027 checks (+1 more)

### Community 52 - "Phoenix Tuner X"
Cohesion: 0.20
Nodes (11): Firmware field upgrade (2027 firmware for Phoenix 26.70), Firmware updates, Licensing (Phoenix Pro), Phoenix Tuner X, Pigeon 3 limits, Plotting and controlling devices, Phoenix Pro Season Pass and license activation, Self Test Snapshot for hardware faults and Pro license check (+3 more)

### Community 53 - "Project Layout Overview"
Cohesion: 0.18
Nodes (9): config.chor Choreo robot config (mass, MOI, wheel radius, gearing, bumpers, motor limits, saved poses), Choreo .traj trajectory files (saved next to config.chor, deployed with the code), Build and checks, Field coordinates (Center/Red), How the pieces connect, Overview, Project layout, Running in simulation (+1 more)

### Community 54 - "Vision Pose Estimator"
Cohesion: 0.31
Nodes (4): VisionPoseEstimator (filters and std devs), org.wpilib.fields.Field replaces AprilTagFieldLayout, VisionPoseEstimator, VisionPoseEstimatorConstants

### Community 55 - "Deploy & Offline Builds"
Cohesion: 0.25
Nodes (11): 9. Deploy to SystemCore, GradleRIO deploy to SystemCore (robot.local, team 334, /home/systemcore/deploy), Troubleshooting, How our code gets onto it, robot.local networking (10.TE.AM.2 fallback, NT4 only), GradleRIO SystemCore deploy target (robot.local, /home/systemcore/deploy), Offline builds (Gradle cache, 30-day cache clear, --offline), Pre-event checklist (pull branch, build online, deploy or sim once, no vendordep changes at the event) (+3 more)

### Community 57 - "Simulation Debugging"
Cohesion: 0.29
Nodes (8): Connecting, Phoenix Diagnostics Server (Tuner X connection target), AdvantageScope Coordinate System set to Center/Red (Systemcore), Running in simulation workflow, Blue-corner coprocessor layout converted to Center/Red frame, PhotonVision VisionSystemSim, Simulation debugging (full vision pipeline via VisionSystemSim), Simulation GUI (simgui-ds.json maps port 0 to Keyboard 0)

### Community 58 - "Docs Index & Design Records"
Cohesion: 0.22
Nodes (9): docs/superpowers design specs and plans (working records, not part of the site), Team 334 Robotics Docs, Where to start, Working on these docs, WPILib 2027 migration implementation plan, Plan review focus (red auto, disable mid-auto, vision frame, FMS, fault clear), Verified 2027 API facts, WPILib 2027 migration design spec (+1 more)

### Community 59 - "CAN Ports & Power Distribution"
Cohesion: 0.31
Nodes (4): CAN buses, WPILib CANPort buses (CAN_S0-S4 SystemCore, D0-D19 Motioncore), Power distribution, Ports

### Community 60 - "Swerve Tuning Guide"
Cohesion: 0.22
Nodes (9): 1. Phoenix Tuner X swerve generator, 2. Wheel radius characterization, 3. SysId, 4. Chassis MOI and Choreo limits, Getting the data into SysId, Reading the results, Running, Tuning swerve (+1 more)

### Community 61 - "Gradle Wrapper & Java"
Cohesion: 0.36
Nodes (4): What Java is and how our code runs, 5. Build, Gradle wrapper (gradlew, Gradle 9.4.1), If the terminal can't find Java

### Community 62 - "Everyday Git Commands"
Cohesion: 0.29
Nodes (7): add: choose what to commit, commit: save a snapshot, diff: see the changes, log: see history, pull and push: sync with GitHub, status: what is going on?, The everyday commands

### Community 63 - "Autos with Choreo Guide"
Cohesion: 0.29
Nodes (7): Adding an auto, Autos with Choreo, Making a path, Not supported yet, Picking autos, Troubleshooting, Versions

### Community 64 - "Version Matching Rules"
Cohesion: 0.33
Nodes (4): WPILib yearly changelog, Writing style, Version matching, Five version-matching rules (wpilibYear, WPILib with vendordeps, firmware, PhotonVision, Choreo)

### Community 67 - "CTRE CAN Bus & CANivore"
Cohesion: 0.60
Nodes (5): CAN buses and `CANBus`, Phoenix 6 CANBus required in every device constructor (26.70), CANBus health logging (Utilization, Bus Off Count, Tx Full Count, REC, TEC), CANivore named "swerve" carrying all 13 swerve devices, CTRE odometry rate (250 Hz on CAN FD, 100 Hz on CAN 2.0; SwerveConstants.odometryFrequency)

### Community 69 - "Coroutine Command Patterns"
Cohesion: 0.50
Nodes (4): Coroutine commands (yield/wait/await/fork/park), Fork-and-wait instead of until() for hard stops, whenExited cleanup (runs on cancel or disable), Disabled behavior (requiring commands canceled, noRequirements keep running)

### Community 71 - "Tunables & NetworkTables"
Cohesion: 0.60
Nodes (4): DogLog tunable (created once as a field, edited in AdvantageScope Tuning Mode), NetworkTables (live robot-laptop link), Tunables, AdvantageScope Tuning Mode

## Ambiguous Edges - Review These
- `Elevator drum-rotation and cascade-stage conversion` → `R2025 season robot (reference gains and ratios)`  [AMBIGUOUS]
  docs/tuning/mechanisms.md · relation: conceptually_related_to

## Knowledge Gaps
- **30 isolated node(s):** `FIRST and WPILib Contributors`, `FORWARD_DYNAMIC`, `FORWARD_QUASISTATIC`, `REVERSE_DYNAMIC`, `REVERSE_QUASISTATIC` (+25 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 188 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **15 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve Mechanism Core` to `Docs Hub & Cross-Links`, `Vision Tests & Heading Gate`, `Utility & SysId OpModes`, `Limelight Camera Integration`, `AdvancedMechanism & Tests`, `Package Imports & org.wpilib Move`, `Field Origin & Coordinate Frames`, `Robot Entry & DogLog Setup`, `Teleop OpModes`, `Tuner Constants & Sim Thread`, `Mechanism & SelfChecked Interfaces`, `Estimator Imports & Units`, `Vendordep Versions`, `Choreo Trajectory Following`, `CommandOpMode & Robot Loop`, `Vision Latency & Timestamps`, `Loop Timing & Periodic`, `Phoenix 6 Config Application`, `Holonomic Controller`, `SystemCore Onboard IMU`, `CTRE Swerve Requests`, `CTRE Device Fault Checks`, `Vision HDR & Debug Logging`, `CTRE Devices & CTREUtil`, `Agent & Coding Rules`, `Swerve Closed-Loop Gains`, `Tuner Drivetrain Constants`, `CTRE SwerveDrivetrain API`, `Project Layout Overview`, `Swerve SysId & Self Checks`, `Simulation Debugging`, `Autos Test Imports`, `Driver Bindings`, `Field-Centric Alliance Driving`, `Tunables & NetworkTables`?**
  _High betweenness centrality (0.175) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `Swerve` (e.g. with `Tuner X Log Extractor (hoot to WPILOG/MCAP, Deep Scan)` and `Swerve mechanism`) actually correct?**
  _`Swerve` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `FIRST and WPILib Contributors`, `FORWARD_DYNAMIC`, `FORWARD_QUASISTATIC` to the rest of the system?**
  _30 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Docs Hub & Cross-Links` be split into smaller, more focused modules?**
  _Cohesion score 0.0777928539122569 - nodes in this community are weakly interconnected._
- **Why does `TunerConstants` connect `Tuner Constants & Sim Thread` to `Docs Hub & Cross-Links`, `CTRE Device Fault Checks`, `CTRE CAN Bus & CANivore`, `Package Imports & org.wpilib Move`, `CTRE Devices & CTREUtil`, `Swerve Closed-Loop Gains`, `Tuner Drivetrain Constants`, `CTRE SwerveDrivetrain API`, `Vendordep Versions`, `Swerve Notes & Pigeon 3`, `Project Layout Overview`, `Phoenix 6 Config Application`, `Swerve Tuning Guide`, `Team Workflow & PR Rules`?**
  _High betweenness centrality (0.074) - this node is a cross-community bridge._
- **Are the 16 inferred relationships involving `TunerConstants` (e.g. with `CAN buses and `CANBus`` and `Configs`) actually correct?**
  _`TunerConstants` has 16 INFERRED edges - model-reasoned connections that need verification._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Elevator drum-rotation and cascade-stage conversion` and `R2025 season robot (reference gains and ratios)`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._