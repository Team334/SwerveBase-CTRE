# Graph Report - SwerveBase-CTRE-2027  (2026-12-13)

## Corpus Check
- 80 files · ~68,328 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 9 file(s) not represented in the graph (top: (none) 2, .traj 2, .jar 1)

## Summary
- 1257 nodes · 3146 edges · 77 communities (57 shown, 20 thin omitted)
- Extraction: 78% EXTRACTED · 22% INFERRED · 0% AMBIGUOUS · INFERRED: 683 edges (avg confidence: 0.9)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `e7552a3d`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- Constants.java
- Set up your computer
- Input Streams & Java Lambdas
- Logging and debugging
- HolonomicController
- Limelight NetworkTables Access
- Swerve Mechanism Core
- Swerve.java
- Vision Pose Estimator
- FieldFrame (blue-corner to Center/Red converter)
- AdvancedMechanism & Tests
- Limelight Pose Estimates
- Gains & Control Requests
- Vision Estimator Tests
- SysId OpModes
- Faults Table & Status Signals
- index.md
- Utility OpModes
- CAN Bus & Tuner Constants
- Test
- Robot Tests & FMS Telemetry
- AprilTags & Camera Calibration
- Fault Logger Pipeline
- Agent Rules & PR Checklist
- FaultLogger
- Java basics for FRC
- CTRE Device Fault Checks
- Git Basics
- list
- OpMode (@Teleop/@Autonomous/@Utility)
- Gradle & Dev Toolchain
- Project README Features
- Test Setup & Periodic Hooks
- AutosTest.java
- Robot.java
- CTRE Swerve Requests
- Pose Solving Strategies
- Vendordeps Guide
- Team Git Workflow
- Vision Heading Gate
- .robotPeriodic
- Teleop Drive Modes
- Vision Filters & Heading Gate Docs
- Mechanism Tuning Guide
- FilteredPIDController
- org.wpilib.command3.Command
- Swerve SysId routines (Steer, Rotation; Translation commented out)
- VisionPoseEstimate
- Coroutine commands (yield/wait/await/fork/park)
- WPILib 2027 Changes
- com.ctre.phoenix6.CANBus
- Vision Latency & Timestamps
- Swerve Tuning Guide
- Phoenix 6 Configs & Limits
- SystemCore Onboard IMU
- SystemCore Overview
- TunerSwerveDrivetrain
- TimeoutLinearFilter
- Limelight MegaTag Estimates
- Robot
- Vision with PhotonVision
- Phoenix Tuner X
- Tuner Generator to TunerConstants
- Commands v3 Guide
- Swerve Notes Design
- Limelight Raw Targets
- Mechanism Command Rules
- Robot Main Entry
- Limelight IMU Data
- Superstructure Stub
- Deploy Directory

## God Nodes (most connected - your core abstractions)
1. `LimelightHelpers` - 108 edges
2. `Swerve` - 98 edges
3. `Robot` - 52 edges
4. `TunerConstants` - 48 edges
5. `FaultLogger` - 46 edges
6. `Fault` - 32 edges
7. `VisionPoseEstimator` - 30 edges
8. `VisionPoseEstimatorTest` - 27 edges
9. `HolonomicController` - 26 edges
10. `FaultType` - 25 edges

## Surprising Connections (you probably didn't know these)
- `switch` --references--> `FaultLogger`  [INFERRED]
  docs/java/basics.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Tunables` --references--> `Constants`  [INFERRED]
  docs/logging-and-debugging.md → src/main/java/frc/robot/Constants.java
- `Two Units classes (org.wpilib.units.Units vs org.wpilib.math.util.Units)` --references--> `Constants`  [INFERRED]
  docs/systemcore/wpilib-2027.md → src/main/java/frc/robot/Constants.java
- `Adding a camera` --references--> `VisionConstants`  [INFERRED]
  docs/guides/vision-photonvision.md → src/main/java/frc/robot/Constants.java
- `Setup` --references--> `VisionConstants`  [INFERRED]
  docs/guides/vision-photonvision.md → src/main/java/frc/robot/Constants.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Ordered swerve tuning pipeline (each step depends on the previous)** — docs_tuning_swerve_tuner_x_generator, docs_tuning_swerve_wheel_radius_characterization, docs_tuning_swerve_sysid_routines, docs_tuning_swerve_drive_gains_amps, docs_tuning_swerve_chassis_moi, docs_tuning_swerve_pose_pid_slip_current [EXTRACTED 1.00]
- **Beginner docs learning path (setup, Java, git, SystemCore, OpModes, Commands v3, codebase)** — docs_start_setup, docs_java_basics, docs_java_classes_and_objects, docs_java_lambdas_and_generics, docs_git_basics, docs_git_team_workflow, docs_systemcore_overview, docs_guides_robot_loop_and_opmodes, docs_guides_commands_v3, docs_guides_overview [EXTRACTED 1.00]
- **Commands v3 core model (Mechanism, coroutine, OpMode, scope, robotPeriodic)** — docs_guides_commands_v3_mechanism, docs_guides_commands_v3_coroutine, docs_guides_robot_loop_and_opmodes_opmode, docs_guides_robot_loop_and_opmodes_binding_scope, docs_guides_robot_loop_and_opmodes_robotperiodic [EXTRACTED 1.00]
- **Docs publishing pipeline (pinned Zensical, strict build, GitHub Pages)** — requirements_docs, docs_start_building_these_docs_zensical, docs_start_building_these_docs_strict_build, github_workflows_docs_deploy_job, docs_start_building_these_docs_github_pages_site [EXTRACTED 1.00]
- **Robot logging stack (loggers to .wpilog/.hoot, viewed in AdvantageScope)** — doglog, epilogue, datalogmanager, signallogger, docs_logging_and_debugging_wpilog, docs_logging_and_debugging_hoot_file, docs_logging_and_debugging_advantagescope [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Blue-wall to Center/Red frame conversion pipeline** — docs_guides_overview_fieldframe, docs_guides_overview_center_red_frame, docs_vision_apriltags_blue_wall_frame, docs_guides_autos_choreo_autos_followtrajectory, docs_guides_vision_photonvision_visionposeestimator, docs_guides_vision_photonvision_limelightcamera, docs_guides_robot_loop_and_opmodes_field_centric_driving [INFERRED 0.85]
- **Vision estimate to odometry fusion flow** — docs_guides_vision_photonvision_estimate_strategy, docs_guides_vision_photonvision_rejection_filters, docs_guides_vision_photonvision_std_dev_scaling, docs_guides_vision_photonvision_vision_heading_gate, docs_vision_apriltags_latency_compensation, docs_guides_vision_photonvision_addvisionmeasurement [INFERRED 0.95]

## Communities (77 total, 20 thin omitted)

### Community 0 - "Constants.java"
Cohesion: 0.19
Nodes (3): Constants, SwerveConstants, VisionConstants

### Community 1 - "Set up your computer"
Cohesion: 0.14
Nodes (14): 10. Run the code on the robot, 1. Install the WPILib 2027 bundle, 2. Install the FIRST Driver Station, 3. Install git and get the code, 4. Open the project in WPILib VS Code, 5. Build, 6. Run the tests, 7. Format the code (+6 more)

### Community 2 - "Input Streams & Java Lambdas"
Cohesion: 0.06
Nodes (25): null and Optional, Classes and objects, Classes, objects, fields, constructors, Enums, Inheritance: extends, Interfaces: implements, Nested and inner static classes, Records (+17 more)

### Community 3 - "Logging and debugging"
Cohesion: 0.11
Nodes (18): Build and checks, Field coordinates (Center/Red), How the pieces connect, Overview, Project layout, Running in simulation, AdvantageScope, CTRE SignalLogger and hoot files (+10 more)

### Community 4 - "HolonomicController"
Cohesion: 0.13
Nodes (3): DogLog tunable (created once as a field, edited in AdvantageScope Tuning Mode), NetworkTables (live robot-laptop link), HolonomicController

### Community 6 - "Swerve Mechanism Core"
Cohesion: 0.08
Nodes (6): Simulation, 200 Hz simulation Notifier running updateSimState, Filters, _ignoreVisionEstimates switch (drop all vision estimates), Swerve, WheelRadiusCharacterizationState

### Community 8 - "Vision Pose Estimator"
Cohesion: 0.14
Nodes (3): VisionPoseEstimator (filters and std devs), VisionPoseEstimator, VisionPoseEstimatorConstants

### Community 9 - "FieldFrame (blue-corner to Center/Red converter)"
Cohesion: 0.10
Nodes (18): Connecting, Phoenix Diagnostics Server (Tuner X connection target), AutoOpModes (DS OpMode list is the auto chooser), Autos.followTrajectory, HolonomicController (pose correction), Center/Red field coordinate frame, Constants (field, vision, gains), FieldFrame (blue-corner to Center/Red converter) (+10 more)

### Community 10 - "AdvancedMechanism & Tests"
Cohesion: 0.12
Nodes (6): AdvancedMechanism (faults and self-check base), FaultLogger and AdvancedMechanism faults (WPILib Alerts), AutoCloseable resources released in tests (UnitTestingUtil.reset), FaultsTable, AdvancedMechanism, AdvancedMechanismTest

### Community 11 - "Limelight Pose Estimates"
Cohesion: 0.19
Nodes (3): PoseEstimate, RawFiducial, LimelightCameraTest

### Community 12 - "Gains & Control Requests"
Cohesion: 0.17
Nodes (15): DogLog / Epilogue logging and tunables, Elevator drum-rotation and cascade-stage conversion, CTRE GravityType (Elevator_Static, Arm_Cosine), Feedforward and PID gains (kS kV kA kG kP kD), Hand tuning kP/kD from SysId feedforward, Motion Magic position control, R2025 season robot (reference gains and ratios), SensorToMechanismRatio (mechanism-unit gains) (+7 more)

### Community 14 - "SysId OpModes"
Cohesion: 0.14
Nodes (11): CommandOpMode, RotationForwardDynamic, RotationForwardQuasistatic, RotationReverseDynamic, RotationReverseQuasistatic, SteerForwardDynamic, SteerForwardQuasistatic, SteerReverseDynamic (+3 more)

### Community 16 - "Faults Table & Status Signals"
Cohesion: 0.19
Nodes (3): Signal update frequency (setUpdateFrequencyForAll, optimizeBusUtilization), StatusSignal refresh vs cached and BaseStatusSignal.refreshAll, Status signals

### Community 17 - "index.md"
Cohesion: 0.10
Nodes (22): Branches in this repo, Adding an auto, Autos with Choreo, Making a path, Not supported yet, Picking autos, Troubleshooting, Versions (+14 more)

### Community 18 - "Utility OpModes"
Cohesion: 0.12
Nodes (9): Utility OpModes (Self Check, Clear Faults, Reset Pose, characterization, SysId), Chassis MOI calculation and Choreo limits, Wheel Radius Characterization OpMode, CalculateMOI, CalculateMotorMaxSpeedAndTorque, ResetPose, SelfCheck, UtilityOpModes (+1 more)

### Community 19 - "CAN Bus & Tuner Constants"
Cohesion: 0.11
Nodes (5): CAN buses and `CANBus`, CANivore named "swerve" carrying all 13 swerve devices, Device list, Swerve CAN ID map (drive 1/3/5/7, steer 2/4/6/8, CANcoders 1-4, Pigeon 1), TunerConstants

### Community 20 - "Test"
Cohesion: 0.15
Nodes (7): SysId.test helper (four tests, optional stop conditions), SysId, Test, FORWARD_DYNAMIC, FORWARD_QUASISTATIC, REVERSE_DYNAMIC, REVERSE_QUASISTATIC

### Community 22 - "AprilTags & Camera Calibration"
Cohesion: 0.18
Nodes (13): AprilTag 36h11 family (6.5 in, FRC 2024 and later), AprilTags and pose estimation, Calibration and the robot-to-camera transform, Camera rotation error check (team 4481 method), Coordinate frames, Camera lens calibration (intrinsics, ChArUco, per resolution), WPILib robot frame (+X forward, +Y left, +Z up, CCW positive), Robot-to-camera Transform3d and pitch sign (negative pitch tilts up) (+5 more)

### Community 23 - "Fault Logger Pipeline"
Cohesion: 0.15
Nodes (10): Fault checks for CTRE devices, FaultLogger CTRE registration (fault signals at 4 Hz, grouped per CAN bus), Active Faults and Total Faults alert groups (ERROR HIGH, WARNING MEDIUM, INFO LOW), FaultLogger pipeline (register, 1 Hz poll, Alerts, DogLog.logFault), Fault, FaultType, ERROR, INFO (+2 more)

### Community 24 - "Agent Rules & PR Checklist"
Cohesion: 0.20
Nodes (9): AGENTS.md (agent rules), Architecture and directory map, CLAUDE.md (points to AGENTS.md), AI-generated pull requests, Checklist before a pull request, Pull requests and reviews, WPILib 2027 migration implementation plan, Verified 2027 API facts (+1 more)

### Community 25 - "FaultLogger"
Cohesion: 0.20
Nodes (11): Testing commands, UnitTestingUtil (scheduler test helpers), Logging and live values, static vs instance, Faults and alerts, Unit tests, `DriverStation` split into `MatchState` and `RobotState`, DriverStation split into MatchState, RobotState and DriverStationErrors (+3 more)

### Community 26 - "Java basics for FRC"
Cohesion: 0.12
Nodes (14): Arrays, Comments and Javadoc, Files, classes and packages, final and static, if / else, Java basics for FRC, Making decisions, Methods (+6 more)

### Community 27 - "CTRE Device Fault Checks"
Cohesion: 0.20
Nodes (8): CTREUtil.attempt (retry blocking config calls up to 5 times, INFO/ERROR fault), Why config calls block, and what `CTREUtil.attempt` does, Pigeon 3 Tuner X limits (no configs/plot/Self Test; mount calibration works), Pigeon 3.0 swap checklist (mount calibration, CCW+, 10-turn drift), Phoenix6 26.70.0-alpha-2 vendordep, Vendordeps in this repo, CTREUtil, CTREUtilTest

### Community 28 - "Git Basics"
Cohesion: 0.11
Nodes (18): add: choose what to commit, commit: save a snapshot, Dangerous, diff: see the changes, Get the code: clone, Git basics, .gitignore, Good commit messages (+10 more)

### Community 29 - "list"
Cohesion: 0.27
Nodes (3): Loop overrun alert (OpModeRobot MEDIUM alert past 20 ms), Loop timing, GcStatsCollector

### Community 30 - "OpMode (@Teleop/@Autonomous/@Utility)"
Cohesion: 0.16
Nodes (11): v2 to v3 cheat sheet, CommandOpMode, Lifecycle, OpMode (@Teleop/@Autonomous/@Utility), OpMode lifecycle (construct on select, start, periodic, end), Abstract classes, Annotations, WPILib 2027 audits (v2 Commands.run, Rotation2d wrap) (+3 more)

### Community 31 - "Gradle & Dev Toolchain"
Cohesion: 0.14
Nodes (12): CI: what runs on a pull request, What Java is and how our code runs, Writing style, GradleRIO deploy to SystemCore (robot.local, team 334, /home/systemcore/deploy), Gradle wrapper (gradlew, Gradle 9.4.1), WPILib 2027 bundle (WPILib VS Code, JDK, tools, AdvantageScope, Elastic), WPILib JDK (Temurin Java 25, JAVA_HOME), Offline builds (Gradle cache, 30-day cache clear, --offline) (+4 more)

### Community 32 - "Project README Features"
Cohesion: 0.13
Nodes (13): Season template flow (Use this template, fresh history, fixes copied by hand), AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging), Epilogue (data logging), Photon Vision, SignalLogger (device logging) (+5 more)

### Community 34 - "AutosTest.java"
Cohesion: 0.14
Nodes (8): How an auto runs, OpModes, Versions, Exceptions and try/catch, BLine branch (BLine-Lib 2027 replaces Choreo on bline only), ChoreoLib 2027.0.0-alpha-3 vendordep (pulls in Gson), Autos, AutosTest

### Community 35 - "Robot.java"
Cohesion: 0.11
Nodes (5): addPeriodic callbacks (FaultLogger.update, Epilogue), Binding and default command scope (global/OpMode/command), Epilogue opt-in logging updated by hand via addPeriodic, The logs at a glance, Epilogue updated by hand via addPeriodic (bind only accepts TimedRobot)

### Community 36 - "CTRE Swerve Requests"
Cohesion: 0.23
Nodes (10): DriveRequestType (OpenLoopVoltage for teleop, Velocity for autos and Drive To), NativeSwerveRequest (built-in requests run in CTRE native code), Swerve requests (FieldCentric, RobotCentric, ApplyFieldVelocity, SwerveDriveBrake, SysId helpers), SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites), The CTRE swerve API, Driver bindings (X brake, A field-centric toggle, Y reset heading), Effectively final lambda capture rule, CTRE Phoenix 6 (+2 more)

### Community 37 - "Pose Solving Strategies"
Cohesion: 0.21
Nodes (8): Estimate strategy (coprocessor multi-tag, else single-tag + gyro trig), fiducialIDsUsed filter (team 340 multi-tag bug), MULTI_TAG_PNP_ON_COPROCESSOR (2+ tags, single solution), One tag plus the gyro: `PNP_DISTANCE_TRIG_SOLVE`, One tag: PnP and the ambiguity problem, PNP_DISTANCE_TRIG_SOLVE (gyro heading picks the PnP solution), Solving for a pose, Two or more tags: multi-tag on the coprocessor

### Community 38 - "Vendordeps Guide"
Cohesion: 0.10
Nodes (21): Firmware field upgrade (2027 firmware for Phoenix 26.70), Firmware updates, Choreo 2027 alpha 3 (2026-format blue-corner paths), ALL_CAPS constant rename (Rotation2d.ZERO, Pose2d.ZERO, Alliance.RED), Package move edu.wpi.first to org.wpilib (with new subpackages), Packages moved to `org.wpilib`, Adding or updating a vendordep, After any change (+13 more)

### Community 39 - "Team Git Workflow"
Cohesion: 0.15
Nodes (8): Feature branches, Keeping your branch up to date, Merge (recommended), Never commit secrets, Rebase, Resolving merge conflicts, Team workflow, Try it

### Community 41 - ".robotPeriodic"
Cohesion: 0.18
Nodes (11): Bindings and default commands, Driver bindings, Enabled vs disabled, Field-centric driving, Robot loop and OpModes, The loop: where periodic code goes, At a match: DogLog goes file-only, DataLogManager .wpilog location and retention (USB drive or /home/systemcore/logs) (+3 more)

### Community 42 - "Teleop Drive Modes"
Cohesion: 0.20
Nodes (8): Comp Drive / Testing Drive teleop speed caps, FIRST Driver Station (separate 2027 download), Simulation GUI (simgui-ds.json maps port 0 to Keyboard 0), Two teleop OpModes (Comp Drive, Testing Drive) and grouped SysId OpModes, WPILib 2027 checks, CompDrive, TeleopOpModes, TestingDrive

### Community 43 - "Vision Filters & Heading Gate Docs"
Cohesion: 0.16
Nodes (12): HDR sun/shade pipeline switching, LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2), Estimate rejection filters (ambiguity, field bounds, max tag distance), Std devs scaled by distance squared and per-camera scalers, Team 1156 'Blinded by the sun' Chief Delphi thread, VisionConstants (cameras, thresholds), Per-camera HDR tunable (default off, 250 ms alternation), Optional Limelights feeding the same estimate lists as Photon cameras (+4 more)

### Community 44 - "Mechanism Tuning Guide"
Cohesion: 0.15
Nodes (13): Arm / wrist, Elevator, Shortcut without SysId, Step 1: write the SysId routine, Step 2: run it and get the log, Step 3: load it in SysId, Step 4: read the results, Step 5: put the gains in and finish by hand (+5 more)

### Community 47 - "Swerve SysId routines (Steer, Rotation; Translation commented out)"
Cohesion: 0.31
Nodes (10): Signal logging (hoot files), SignalLogger .hoot logging (USB drive logs folder or /home/systemcore/logs), Tuner X Log Extractor (hoot to WPILOG/MCAP, Deep Scan), Log Extractor (hoot to WPILOG), owlet command-line hoot converter, .hoot CTRE signal log (SignalLogger), Phoenix Tuner X Log Extractor (hoot to WPILOG), SysId workflow (routine, hoot log, Tuner X convert, analyze) (+2 more)

### Community 48 - "VisionPoseEstimate"
Cohesion: 0.15
Nodes (9): Record array-field equality pitfall (VisionPoseEstimate.detectedTags), Field class with setOrigin (repo uses the Center/Red origin), Fields and the field origin, 2026 field layouts (FRC_2026_REBUILT_WELDED and ANDY_MARK), Field layouts, FieldConstants, LimelightCamera, LimelightCameraConstants (+1 more)

### Community 49 - "Coroutine commands (yield/wait/await/fork/park)"
Cohesion: 0.18
Nodes (8): Build and verification commands (gradlew build, test, spotlessApply, deploy), Coroutine commands (yield/wait/await/fork/park), Fork-and-wait instead of until() for hard stops, Loops, Loops inside robot commands must yield, WPILib build plugin rejects command loops without a yield, Access modifiers, Lambdas in commands

### Community 51 - "WPILib 2027 Changes"
Cohesion: 0.22
Nodes (9): Bringing 2026 code forward, Commands v3, Other changes you might hit, Speeds became velocities, Speeds renamed velocities (ChassisVelocities, SwerveModuleVelocity, toFieldRelative), The robot class: `OpModeRobot` and OpModes, Two Units classes (org.wpilib.units.Units vs org.wpilib.math.util.Units), Units (+1 more)

### Community 54 - "com.ctre.phoenix6.CANBus"
Cohesion: 0.43
Nodes (4): Phoenix 6 CANBus required in every device constructor (26.70), CAN buses, WPILib CANPort buses (CAN_S0-S4 SystemCore, D0-D19 Motioncore), Ports

### Community 55 - "Vision Latency & Timestamps"
Cohesion: 0.32
Nodes (6): CTRE addVisionMeasurement fusion, Utils.fpgaToCurrentTime removed (local shortcut replacement), Monotonic clock and nanosecond RobotController time (silent breaking), Time: monotonic, and nanoseconds, Latency and timestamps, Latency-compensated vision fusion (capture timestamps, odometry history)

### Community 56 - "Swerve Tuning Guide"
Cohesion: 0.20
Nodes (10): 1. Phoenix Tuner X swerve generator, 2. Wheel radius characterization, 3. SysId, 4. Chassis MOI and Choreo limits, 5. Slip current and autos, Getting the data into SysId, Reading the results, Running (+2 more)

### Community 57 - "Phoenix 6 Configs & Limits"
Cohesion: 0.18
Nodes (10): Configs, Control request objects (DutyCycleOut, VoltageOut, Velocity/Position, Motion Magic, TorqueCurrentFOC), Control requests, CTRE Phoenix 6, Current limits, Neutral mode, Neutral mode Brake/Coast via configNeutralMode, SlipCurrent overrides the drive stator limit and peak torque current (+2 more)

### Community 58 - "SystemCore Onboard IMU"
Cohesion: 0.44
Nodes (5): SystemCore onboard IMU logged beside Pigeon (not fused), OnboardIMU with MountOrientation (FLAT, LANDSCAPE, PORTRAIT), The onboard IMU, Unwrapped yaw total from angleModulus per-loop deltas, `Rotation2d` angles now wrap

### Community 59 - "SystemCore Overview"
Cohesion: 0.20
Nodes (11): How our code gets onto it, Networking, OpModes: how you pick what the robot does, robot.local networking (10.TE.AM.2 fallback, NT4 only), SystemCore, SystemCore robot controller (Limelight-built, Raspberry Pi CM5, RP2350 Smart I/O), GradleRIO SystemCore deploy target (robot.local, /home/systemcore/deploy), SystemCore OS update (.llupdate flashed from robot.local) (+3 more)

### Community 60 - "TunerSwerveDrivetrain"
Cohesion: 0.25
Nodes (3): CTRE SwerveDrivetrain API (250 Hz odometry thread, vision fusion, swerve requests), Filtering bad estimates, TunerSwerveDrivetrain

### Community 62 - "Limelight MegaTag Estimates"
Cohesion: 0.57
Nodes (3): Limelight: MegaTag1 and MegaTag2, Limelight MegaTag1 (solves heading from tags, used with 2+ tags), Limelight MegaTag2 (robot yaw in, ambiguity-free single tag)

### Community 63 - "Robot"
Cohesion: 0.18
Nodes (9): OpModeRobot (replaces TimedRobot), DogLog options in Robot constructor (captureDs, ntTunables, setPdh), Power distribution, PowerDistribution(CANPort, id, ModuleType.REV) handed to DogLog, TimedRobot to OpModeRobot migration (robotInit gone, Test becomes Utility), AutoOpModes, Example, TrenchNeutralBump (+1 more)

### Community 64 - "Vision with PhotonVision"
Cohesion: 0.29
Nodes (7): Adding a camera, How an estimate is made, Known issues / TODOs, Logging, Setup, Simulation, Vision with PhotonVision

### Community 65 - "Phoenix Tuner X"
Cohesion: 0.16
Nodes (13): Swerve closed-loop setup: drive TorqueCurrentFOC (amps), steer Voltage, RemoteCANcoder feedback, Phoenix Pro and FOC, Phoenix Pro features (FOC, TorqueCurrentFOC, fused/synced CANcoder, time-synced signals), Configs, Licensing (Phoenix Pro), Phoenix Tuner X, Pigeon 3 limits, Plotting and controlling devices (+5 more)

### Community 66 - "Tuner Generator to TunerConstants"
Cohesion: 0.70
Nodes (3): From generator output to `TunerConstants.java`, Phoenix Tuner X swerve project generator, TunerConstants (customized generated file)

### Community 67 - "Commands v3 Guide"
Cohesion: 0.29
Nodes (6): Commands v3, Mechanisms (was Subsystem), Sequences and cleanup, Stopping on a condition, Triggers and default commands, Writing a command

### Community 68 - "Swerve Notes Design"
Cohesion: 0.29
Nodes (6): BLine, Defense mode removed (code, constants, dpad-up binding, test), Non-goals, Robot updates, Team 334 Swerve Drive Notes (source of this design), Team 334 swerve notes: design (approved 2026-12-12)

### Community 71 - "Mechanism Command Rules"
Cohesion: 0.33
Nodes (6): Mechanism interface (replaces Subsystem), One command per mechanism (withPriority interrupts), whenExited cleanup (runs on cancel or disable), WPILib Commands v3 docs and v2 migration guide, Disabled behavior (requiring commands canceled, noRequirements keep running), robotPeriodic loop (mechanism periodic + Scheduler.run)

## Ambiguous Edges - Review These
- `Swerve` → `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)`  [AMBIGUOUS]
  docs/ctre/phoenix6.md · relation: references
- `Elevator drum-rotation and cascade-stage conversion` → `R2025 season robot (reference gains and ratios)`  [AMBIGUOUS]
  docs/tuning/mechanisms.md · relation: conceptually_related_to
- `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)` → `Drive closed loop on TorqueCurrentFOC, steer on Voltage`  [AMBIGUOUS]
  docs/ctre/phoenix6.md · relation: conceptually_related_to

## Knowledge Gaps
- **27 isolated node(s):** `FORWARD_QUASISTATIC`, `REVERSE_QUASISTATIC`, `FORWARD_DYNAMIC`, `REVERSE_DYNAMIC`, `INFO` (+22 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 232 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **20 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `Swerve` connect `Swerve Mechanism Core` to `Input Streams & Java Lambdas`, `HolonomicController`, `Swerve.java`, `Vision Pose Estimator`, `FieldFrame (blue-corner to Center/Red converter)`, `AdvancedMechanism & Tests`, `Gains & Control Requests`, `SysId OpModes`, `Limelight 3D Pose Getters`, `Utility OpModes`, `Test`, `Fault Logger Pipeline`, `CTRE Device Fault Checks`, `AutosTest.java`, `Robot.java`, `CTRE Swerve Requests`, `Pose Solving Strategies`, `Vendordeps Guide`, `Vision Heading Gate`, `.robotPeriodic`, `Teleop Drive Modes`, `Vision Filters & Heading Gate Docs`, `FilteredPIDController`, `org.wpilib.command3.Command`, `Swerve SysId routines (Steer, Rotation; Translation commented out)`, `VisionPoseEstimate`, `Coroutine commands (yield/wait/await/fork/park)`, `Tuner Drivetrain Constants`, `WPILib 2027 Changes`, `Vision Latency & Timestamps`, `SystemCore Onboard IMU`, `TunerSwerveDrivetrain`, `TimeoutLinearFilter`, `Robot`, `Tuner Generator to TunerConstants`, `Swerve Notes Design`, `Mechanism Command Rules`?**
  _High betweenness centrality (0.175) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `LimelightHelpers` (e.g. with `LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2)` and `Optional Limelights feeding the same estimate lists as Photon cameras`) actually correct?**
  _`LimelightHelpers` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `FORWARD_QUASISTATIC`, `REVERSE_QUASISTATIC`, `FORWARD_DYNAMIC` to the rest of the system?**
  _27 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Set up your computer` be split into smaller, more focused modules?**
  _Cohesion score 0.14285714285714285 - nodes in this community are weakly interconnected._
- **Why does `LimelightHelpers` connect `Limelight NetworkTables Access` to `HolonomicController`, `Limelight Raw Targets`, `Limelight IMU Data`, `Vision Filters & Heading Gate Docs`, `Limelight Pose Estimates`, `.getT2DArray`, `Limelight 3D Pose Getters`, `VisionPoseEstimate`, `LimelightHelpers.java`, `.getLimelightNTTableEntry`, `AprilTags & Camera Calibration`, `Limelight MegaTag Estimates`?**
  _High betweenness centrality (0.135) - this node is a cross-community bridge._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Swerve` and `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)`?**
  _Edge tagged AMBIGUOUS (relation: references) - confidence is low._
- **What is the exact relationship between `Elevator drum-rotation and cascade-stage conversion` and `R2025 season robot (reference gains and ratios)`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._