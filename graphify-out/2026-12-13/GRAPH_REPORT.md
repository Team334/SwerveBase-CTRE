# Graph Report - SwerveBase-CTRE-2027  (2026-12-13)

## Corpus Check
- 35 files · ~68,528 words
- Verdict: corpus is large enough that graph structure adds value.

## Summary
- 1295 nodes · 3141 edges · 76 communities (59 shown, 17 thin omitted)
- Extraction: 80% EXTRACTED · 20% INFERRED · 0% AMBIGUOUS · INFERRED: 635 edges (avg confidence: 0.91)
- Token cost: 287,971 input · 0 output

## Community Hubs (Navigation)
- Constants & Vision Config
- Field Frame & Computer Setup
- Input Streams & Java Lambdas
- Logging & SysId Workflow
- Holonomic & PID Controllers
- Limelight NetworkTables Access
- Swerve Mechanism Core
- Swerve & Autos Imports
- Vision Pose Estimator
- Fault & Utility Tests
- AdvancedMechanism & Tests
- Limelight Pose Estimates
- Gains & Control Requests
- Vision Estimator Tests
- SysId OpModes
- Faults Table & Status Signals
- Utility OpModes
- CAN Bus & Tuner Constants
- Docs Build & Deploy
- Robot Tests & FMS Telemetry
- AprilTags & Camera Calibration
- Fault Logger Pipeline
- Agent Rules & PR Checklist
- Vendordeps & Fault Alerts
- Java Basics & Coroutines
- CTRE Device Fault Checks
- Git Basics
- Debugging Checklist & GC Stats
- Robot Class & Teleop OpModes
- Gradle & Dev Toolchain
- Project README Features
- Test Setup & Periodic Hooks
- Autos & Choreo Trajectories
- Robot Logs & DataLog
- CTRE Swerve Requests
- Pose Solving Strategies
- Vendordeps Guide
- Team Git Workflow
- Vision Heading Gate
- Robot Loop & OpModes Guide
- Teleop Drive Modes
- Vision Filters & Heading Gate Docs
- Mechanism Tuning Guide
- Field Layouts & Constants
- Unit Tests & DriverStation Split
- Driver Bindings & Swerve SysId
- Limelight Camera
- Java Classes & Objects
- WPILib 2027 Changes
- Limelight NetworkTables Entries
- Commands v3 Migration & Logs
- Vision Latency & Timestamps
- Swerve Tuning Guide
- Phoenix 6 Configs & Limits
- SystemCore Onboard IMU
- SystemCore Overview
- Phoenix Tuner X
- Choreo Autos Guide
- Limelight MegaTag Estimates
- Auto OpModes
- Swerve Simulation
- Phoenix Pro & FOC
- Tuner Generator to TunerConstants
- Commands v3 Guide
- Swerve Notes Design
- Limelight Raw Targets
- CI & Formatting
- Mechanism Command Rules
- Robot Main Entry
- Limelight IMU Data
- Superstructure Stub
- Deploy Directory

## God Nodes (most connected - your core abstractions)
1. `LimelightHelpers` - 108 edges
2. `Swerve` - 97 edges
3. `TunerConstants` - 48 edges
4. `FaultLogger` - 44 edges
5. `Robot` - 38 edges
6. `VisionPoseEstimator` - 28 edges
7. `VisionPoseEstimatorTest` - 27 edges
8. `Fault` - 27 edges
9. `HolonomicController` - 24 edges
10. `SwerveConstants` - 24 edges

## Surprising Connections (you probably didn't know these)
- `switch` --references--> `FaultLogger`  [INFERRED]
  docs/java/basics.md → src/main/java/frc/lib/fault/FaultLogger.java
- `Generics` --references--> `VisionPoseEstimate`  [INFERRED]
  docs/java/lambdas-and-generics.md → src/main/java/frc/robot/utils/VisionPoseEstimator.java
- `The devices we use` --references--> `TunerConstants`  [INFERRED]
  docs/ctre/phoenix6.md → src/main/java/frc/robot/generated/TunerConstants.java
- `Tunables` --references--> `Constants`  [INFERRED]
  docs/logging-and-debugging.md → src/main/java/frc/robot/Constants.java
- `5. Slip current and autos` --references--> `SwerveConstants`  [INFERRED]
  docs/tuning/swerve.md → src/main/java/frc/robot/Constants.java

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Commands v3 core model (Mechanism, coroutine, OpMode, scope, robotPeriodic)** — docs_guides_commands_v3_mechanism, docs_guides_commands_v3_coroutine, docs_guides_robot_loop_and_opmodes_opmode, docs_guides_robot_loop_and_opmodes_binding_scope, docs_guides_robot_loop_and_opmodes_robotperiodic [EXTRACTED 1.00]
- **Logging and Telemetry Stack** — readme_signallogger, readme_epilogue, readme_doglog, readme_device_fault_logging [INFERRED 0.85]
- **Vision Pose Estimation Pipeline** — readme_photon_vision, readme_apriltag_processing, readme_visionposeestimator, readme_ctre_swerve_generator [INFERRED 0.85]
- **Robot logging stack (loggers to .wpilog/.hoot, viewed in AdvantageScope)** — doglog, epilogue, datalogmanager, signallogger, docs_logging_and_debugging_wpilog, docs_logging_and_debugging_hoot_file, docs_logging_and_debugging_advantagescope [EXTRACTED 1.00]
- **Beginner docs learning path (setup, Java, git, SystemCore, OpModes, Commands v3, codebase)** — docs_start_setup, docs_java_basics, docs_java_classes_and_objects, docs_java_lambdas_and_generics, docs_git_basics, docs_git_team_workflow, docs_systemcore_overview, docs_guides_robot_loop_and_opmodes, docs_guides_commands_v3, docs_guides_overview [EXTRACTED 1.00]
- **Docs publishing pipeline (pinned Zensical, strict build, GitHub Pages)** — requirements_docs, docs_start_building_these_docs_zensical, docs_start_building_these_docs_strict_build, github_workflows_docs_deploy_job, docs_start_building_these_docs_github_pages_site [EXTRACTED 1.00]
- **Blue-wall to Center/Red frame conversion pipeline** — docs_guides_overview_fieldframe, docs_guides_overview_center_red_frame, docs_vision_apriltags_blue_wall_frame, docs_guides_autos_choreo_autos_followtrajectory, docs_guides_vision_photonvision_visionposeestimator, docs_guides_vision_photonvision_limelightcamera, docs_guides_robot_loop_and_opmodes_field_centric_driving [INFERRED 0.85]
- **Ordered swerve tuning pipeline (each step depends on the previous)** — docs_tuning_swerve_tuner_x_generator, docs_tuning_swerve_wheel_radius_characterization, docs_tuning_swerve_sysid_routines, docs_tuning_swerve_drive_gains_amps, docs_tuning_swerve_chassis_moi, docs_tuning_swerve_pose_pid_slip_current [EXTRACTED 1.00]
- **Vision estimate to odometry fusion flow** — docs_guides_vision_photonvision_estimate_strategy, docs_guides_vision_photonvision_rejection_filters, docs_guides_vision_photonvision_std_dev_scaling, docs_guides_vision_photonvision_vision_heading_gate, docs_vision_apriltags_latency_compensation, docs_guides_vision_photonvision_addvisionmeasurement [INFERRED 0.95]

## Communities (76 total, 17 thin omitted)

### Community 0 - "Constants & Vision Config"
Cohesion: 0.06
Nodes (18): Phoenix 6 CANBus required in every device constructor (26.70), Adding a camera, Filters, How an estimate is made, _ignoreVisionEstimates switch (drop all vision estimates), Known issues / TODOs, Logging, Setup (+10 more)

### Community 1 - "Field Frame & Computer Setup"
Cohesion: 0.06
Nodes (31): Connecting, Phoenix Diagnostics Server (Tuner X connection target), Choreo 2027 alpha 3 (2026-format blue-corner paths), Center/Red field coordinate frame, Constants (field, vision, gains), FieldFrame (blue-corner to Center/Red converter), Running in simulation workflow, Field-centric driving with alliance operator-forward (+23 more)

### Community 2 - "Input Streams & Java Lambdas"
Cohesion: 0.07
Nodes (16): null and Optional, Records, Collections, Functional interfaces we use, Generics, InputStream lazy chaining (deadband, negate, signedPow), Lambdas, Lambdas, generics and collections (+8 more)

### Community 3 - "Logging & SysId Workflow"
Cohesion: 0.06
Nodes (33): Signal logging (hoot files), SignalLogger .hoot logging (USB drive logs folder or /home/systemcore/logs), Tuner X Log Extractor (hoot to WPILOG/MCAP, Deep Scan), Log Extractor (hoot to WPILOG), owlet command-line hoot converter, Build and checks, Field coordinates (Center/Red), How the pieces connect (+25 more)

### Community 4 - "Holonomic & PID Controllers"
Cohesion: 0.08
Nodes (3): DogLog tunable (created once as a field, edited in AdvantageScope Tuning Mode), FilteredPIDController, HolonomicController

### Community 6 - "Swerve Mechanism Core"
Cohesion: 0.09
Nodes (5): CTRE SwerveDrivetrain API (250 Hz odometry thread, vision fusion, swerve requests), Simulation debugging (full vision pipeline via VisionSystemSim), TunerSwerveDrivetrain, Swerve, WheelRadiusCharacterizationState

### Community 8 - "Vision Pose Estimator"
Cohesion: 0.12
Nodes (3): VisionPoseEstimator (filters and std devs), VisionPoseEstimator, VisionPoseEstimatorConstants

### Community 9 - "Fault & Utility Tests"
Cohesion: 0.11
Nodes (7): Active Faults and Total Faults alert groups (ERROR HIGH, WARNING MEDIUM, INFO LOW), FaultType, ERROR, INFO, WARNING, AutosTest, CommandOpModeTest

### Community 10 - "AdvancedMechanism & Tests"
Cohesion: 0.13
Nodes (3): AdvancedMechanism, AdvancedMechanismTest, TestImpl

### Community 11 - "Limelight Pose Estimates"
Cohesion: 0.15
Nodes (3): PoseEstimate, RawFiducial, LimelightCameraTest

### Community 12 - "Gains & Control Requests"
Cohesion: 0.10
Nodes (21): Control request objects (DutyCycleOut, VoltageOut, Velocity/Position, Motion Magic, TorqueCurrentFOC), Control requests, AutoOpModes (DS OpMode list is the auto chooser), Autos.followTrajectory, HolonomicController (pose correction), Robot (OpModeRobot), Swerve mechanism, Plan review focus (red auto, disable mid-auto, vision frame, FMS, fault clear) (+13 more)

### Community 14 - "SysId OpModes"
Cohesion: 0.18
Nodes (9): RotationForwardDynamic, RotationForwardQuasistatic, RotationReverseDynamic, RotationReverseQuasistatic, SteerForwardDynamic, SteerForwardQuasistatic, SteerReverseDynamic, SteerReverseQuasistatic (+1 more)

### Community 16 - "Faults Table & Status Signals"
Cohesion: 0.12
Nodes (4): Signal update frequency (setUpdateFrequencyForAll, optimizeBusUtilization), StatusSignal refresh vs cached and BaseStatusSignal.refreshAll, Status signals, FaultsTable

### Community 18 - "Utility OpModes"
Cohesion: 0.13
Nodes (11): Utility OpModes (Self Check, Clear Faults, Reset Pose, characterization, SysId), Chassis MOI calculation and Choreo limits, Wheel Radius Characterization OpMode, CommandOpMode, CalculateMOI, CalculateMotorMaxSpeedAndTorque, ClearFaults, ResetPose (+3 more)

### Community 19 - "CAN Bus & Tuner Constants"
Cohesion: 0.11
Nodes (5): CAN buses and `CANBus`, CANivore named "swerve" carrying all 13 swerve devices, Device list, Swerve CAN ID map (drive 1/3/5/7, steer 2/4/6/8, CANcoders 1-4, Pigeon 1), TunerConstants

### Community 20 - "Docs Build & Deploy"
Cohesion: 0.13
Nodes (17): Branches in this repo, Team 334 Robotics Docs, Versions, Where to start, Working on these docs, Adding a page, Building these docs, Check before you commit (+9 more)

### Community 22 - "AprilTags & Camera Calibration"
Cohesion: 0.13
Nodes (16): HDR sun/shade pipeline switching, Team 1156 'Blinded by the sun' Chief Delphi thread, Per-camera HDR tunable (default off, 250 ms alternation), AprilTag 36h11 family (6.5 in, FRC 2024 and later), AprilTags and pose estimation, Calibration and the robot-to-camera transform, Camera rotation error check (team 4481 method), Coordinate frames (+8 more)

### Community 23 - "Fault Logger Pipeline"
Cohesion: 0.23
Nodes (3): FaultLogger pipeline (register, 1 Hz poll, Alerts, DogLog.logFault), Fault, FaultLoggerTest

### Community 24 - "Agent Rules & PR Checklist"
Cohesion: 0.13
Nodes (13): AGENTS.md (agent rules), Build and verification commands (gradlew build, test, spotlessApply, deploy), Architecture and directory map, CLAUDE.md (points to AGENTS.md), AI-generated pull requests, Checklist before a pull request, Pull requests and reviews, final and static (+5 more)

### Community 25 - "Vendordeps & Fault Alerts"
Cohesion: 0.16
Nodes (13): DogLog / Epilogue logging and tunables, FaultLogger and AdvancedMechanism faults (WPILib Alerts), AutoCloseable resources released in tests (UnitTestingUtil.reset), Exceptions and try/catch, static vs instance, Faults and alerts, DogLog 2027.3.0 vendordep (JitPack), Phoenix6 26.70.0-alpha-2 vendordep (+5 more)

### Community 26 - "Java Basics & Coroutines"
Cohesion: 0.12
Nodes (15): Coroutine commands (yield/wait/await/fork/park), Fork-and-wait instead of until() for hard stops, Arrays, Comments and Javadoc, Files, classes and packages, if / else, Java basics for FRC, Loops (+7 more)

### Community 27 - "CTRE Device Fault Checks"
Cohesion: 0.24
Nodes (5): CTREUtil.attempt (retry blocking config calls up to 5 times, INFO/ERROR fault), Fault checks for CTRE devices, FaultLogger CTRE registration (fault signals at 4 Hz, grouped per CAN bus), Why config calls block, and what `CTREUtil.attempt` does, CTREUtilTest

### Community 28 - "Git Basics"
Cohesion: 0.11
Nodes (18): add: choose what to commit, commit: save a snapshot, Dangerous, diff: see the changes, Get the code: clone, Git basics, .gitignore, Good commit messages (+10 more)

### Community 29 - "Debugging Checklist & GC Stats"
Cohesion: 0.14
Nodes (5): DogLog options in Robot constructor (captureDs, ntTunables, setPdh), Loop overrun alert (OpModeRobot MEDIUM alert past 20 ms), The robot did something weird: checklist, Power distribution, GcStatsCollector

### Community 30 - "Robot Class & Teleop OpModes"
Cohesion: 0.21
Nodes (10): OpMode (@Teleop/@Autonomous/@Utility), OpMode lifecycle (construct on select, start, periodic, end), OpModeRobot (replaces TimedRobot), Annotations, Epilogue opt-in logging updated by hand via addPeriodic, PowerDistribution(CANPort, id, ModuleType.REV) handed to DogLog, TimedRobot to OpModeRobot migration (robotInit gone, Test becomes Utility), CompDrive (+2 more)

### Community 31 - "Gradle & Dev Toolchain"
Cohesion: 0.17
Nodes (9): What Java is and how our code runs, GradleRIO deploy to SystemCore (robot.local, team 334, /home/systemcore/deploy), Gradle wrapper (gradlew, Gradle 9.4.1), WPILib 2027 bundle (WPILib VS Code, JDK, tools, AdvantageScope, Elastic), WPILib JDK (Temurin Java 25, JAVA_HOME), How our code gets onto it, GradleRIO SystemCore deploy target (robot.local, /home/systemcore/deploy), Offline builds (Gradle cache, 30-day cache clear, --offline) (+1 more)

### Community 32 - "Project README Features"
Cohesion: 0.13
Nodes (13): Season template flow (Use this template, fresh history, fixes copied by hand), AprilTag Vision Processing, Choreo, CTRE Swerve Generator, DogLog (data logging), Epilogue (data logging), Photon Vision, SignalLogger (device logging) (+5 more)

### Community 34 - "Autos & Choreo Trajectories"
Cohesion: 0.23
Nodes (4): BLine, BLine branch (BLine-Lib 2027 replaces Choreo on bline only), ChoreoLib 2027.0.0-alpha-3 vendordep (pulls in Gson), Autos

### Community 35 - "Robot Logs & DataLog"
Cohesion: 0.15
Nodes (3): NetworkTables (live robot-laptop link), The logs at a glance, .wpilog robot log file (DataLogManager, NT: prefix)

### Community 36 - "CTRE Swerve Requests"
Cohesion: 0.23
Nodes (12): DriveRequestType (OpenLoopVoltage for teleop, Velocity for autos and Drive To), NativeSwerveRequest (built-in requests run in CTRE native code), Swerve requests (FieldCentric, RobotCentric, ApplyFieldVelocity, SwerveDriveBrake, SysId helpers), SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites), The CTRE swerve API, Plotting and controlling devices, Tuner X live plot and direct motor control, Capturing variables (+4 more)

### Community 37 - "Pose Solving Strategies"
Cohesion: 0.16
Nodes (10): Estimate strategy (coprocessor multi-tag, else single-tag + gyro trig), Naming conventions in this repo, Method references, fiducialIDsUsed filter (team 340 multi-tag bug), MULTI_TAG_PNP_ON_COPROCESSOR (2+ tags, single solution), One tag plus the gyro: `PNP_DISTANCE_TRIG_SOLVE`, One tag: PnP and the ambiguity problem, PNP_DISTANCE_TRIG_SOLVE (gyro heading picks the PnP solution) (+2 more)

### Community 38 - "Vendordeps Guide"
Cohesion: 0.16
Nodes (14): Adding or updating a vendordep, After any change, Anatomy of a vendordep, VS Code WPILib Dependency Manager, From the command line, ./gradlew vendordep task (URL or FIRSTLOCAL), GradleRIO wpi.java.vendor hook in build.gradle, In VS Code (Dependency Manager) (+6 more)

### Community 39 - "Team Git Workflow"
Cohesion: 0.15
Nodes (8): Feature branches, Keeping your branch up to date, Merge (recommended), Never commit secrets, Rebase, Resolving merge conflicts, Team workflow, Try it

### Community 41 - "Robot Loop & OpModes Guide"
Cohesion: 0.21
Nodes (9): Bindings and default commands, CommandOpMode, Driver bindings, Enabled vs disabled, Field-centric driving, Lifecycle, OpModes, Robot loop and OpModes (+1 more)

### Community 42 - "Teleop Drive Modes"
Cohesion: 0.23
Nodes (7): Comp Drive / Testing Drive teleop speed caps, FIRST Driver Station (separate 2027 download), Simulation GUI (simgui-ds.json maps port 0 to Keyboard 0), Two teleop OpModes (Comp Drive, Testing Drive) and grouped SysId OpModes, WPILib 2027 audits (v2 Commands.run, Rotation2d wrap), WPILib 2027 checks, TestingDrive

### Community 43 - "Vision Filters & Heading Gate Docs"
Cohesion: 0.27
Nodes (8): LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2), Estimate rejection filters (ambiguity, field bounds, max tag distance), Std devs scaled by distance squared and per-camera scalers, VisionConstants (cameras, thresholds), Filtering bad estimates, Single-tag PnP ambiguity (pose flip, reject at 0.2), Standard deviations and fusion, Vision std dev formula (distance squared x single-tag penalty x camera scaler)

### Community 44 - "Mechanism Tuning Guide"
Cohesion: 0.15
Nodes (13): Arm / wrist, Elevator, Shortcut without SysId, Step 1: write the SysId routine, Step 2: run it and get the log, Step 3: load it in SysId, Step 4: read the results, Step 5: put the gains in and finish by hand (+5 more)

### Community 45 - "Field Layouts & Constants"
Cohesion: 0.23
Nodes (3): 2026 field layouts (FRC_2026_REBUILT_WELDED and ANDY_MARK), Field layouts, FieldConstants

### Community 46 - "Unit Tests & DriverStation Split"
Cohesion: 0.29
Nodes (7): Testing commands, UnitTestingUtil (scheduler test helpers), Unit tests, `DriverStation` split into `MatchState` and `RobotState`, DriverStation split into MatchState, RobotState and DriverStationErrors, UnitTestingUtil, CommandOpMode

### Community 47 - "Driver Bindings & Swerve SysId"
Cohesion: 0.30
Nodes (3): Driver bindings (X brake, A field-centric toggle, Y reset heading), Steer gains in volts (azimuth rotations), Swerve SysId routines (Steer, Rotation; Translation commented out)

### Community 48 - "Limelight Camera"
Cohesion: 0.24
Nodes (7): Record array-field equality pitfall (VisionPoseEstimate.detectedTags), Optional Limelights feeding the same estimate lists as Photon cameras, Field class with setOrigin (repo uses the Center/Red origin), Fields and the field origin, LimelightCamera, LimelightCameraConstants, VisionPoseEstimate

### Community 49 - "Java Classes & Objects"
Cohesion: 0.22
Nodes (10): Abstract classes, Access modifiers, Classes and objects, Classes, objects, fields, constructors, Enums, Inheritance: extends, Interfaces: implements, Nested and inner static classes (+2 more)

### Community 51 - "WPILib 2027 Changes"
Cohesion: 0.18
Nodes (11): Bringing 2026 code forward, Cheat sheet: 2026 to 2027, Epilogue updated by hand via addPeriodic (bind only accepts TimedRobot), Other changes you might hit, Speeds became velocities, Speeds renamed velocities (ChassisVelocities, SwerveModuleVelocity, toFieldRelative), Telemetry and Tunables replaced SmartDashboard, The robot class: `OpModeRobot` and OpModes (+3 more)

### Community 54 - "Commands v3 Migration & Logs"
Cohesion: 0.27
Nodes (8): v2 to v3 cheat sheet, WPILib Commands v3 docs and v2 migration guide, robotPeriodic loop (mechanism periodic + Scheduler.run), DataLogManager .wpilog location and retention (USB drive or /home/systemcore/logs), Logs on the robot, Commands v2 to v3 migration (Subsystem to Mechanism, Scheduler.getDefault), Commands v3, Commands v3 vendordep (conflicts with Commands v2)

### Community 55 - "Vision Latency & Timestamps"
Cohesion: 0.42
Nodes (6): CTRE addVisionMeasurement fusion, Utils.fpgaToCurrentTime removed (local shortcut replacement), Monotonic clock and nanosecond RobotController time (silent breaking), Time: monotonic, and nanoseconds, Latency and timestamps, Latency-compensated vision fusion (capture timestamps, odometry history)

### Community 56 - "Swerve Tuning Guide"
Cohesion: 0.20
Nodes (10): 1. Phoenix Tuner X swerve generator, 2. Wheel radius characterization, 3. SysId, 4. Chassis MOI and Choreo limits, 5. Slip current and autos, Getting the data into SysId, Reading the results, Running (+2 more)

### Community 57 - "Phoenix 6 Configs & Limits"
Cohesion: 0.22
Nodes (8): Configs, CTRE Phoenix 6, Current limits, Neutral mode, Neutral mode Brake/Coast via configNeutralMode, SlipCurrent overrides the drive stator limit and peak torque current, Stator vs supply current limits, The devices we use

### Community 58 - "SystemCore Onboard IMU"
Cohesion: 0.44
Nodes (5): SystemCore onboard IMU logged beside Pigeon (not fused), OnboardIMU with MountOrientation (FLAT, LANDSCAPE, PORTRAIT), The onboard IMU, Unwrapped yaw total from angleModulus per-loop deltas, `Rotation2d` angles now wrap

### Community 59 - "SystemCore Overview"
Cohesion: 0.22
Nodes (9): Networking, OpModes: how you pick what the robot does, robot.local networking (10.TE.AM.2 fallback, NT4 only), SystemCore, SystemCore robot controller (Limelight-built, Raspberry Pi CM5, RP2350 Smart I/O), SystemCore OS update (.llupdate flashed from robot.local), Updating SystemCore, What it is (+1 more)

### Community 60 - "Phoenix Tuner X"
Cohesion: 0.29
Nodes (7): Configs, Firmware field upgrade (2027 firmware for Phoenix 26.70), Firmware updates, Phoenix Tuner X, Pigeon 3 Tuner X limits (no configs/plot/Self Test; mount calibration works), Pigeon 3 limits, Swerve project generator

### Community 61 - "Choreo Autos Guide"
Cohesion: 0.25
Nodes (8): Adding an auto, Autos with Choreo, How an auto runs, Making a path, Not supported yet, Picking autos, Troubleshooting, Versions

### Community 62 - "Limelight MegaTag Estimates"
Cohesion: 0.50
Nodes (3): Limelight: MegaTag1 and MegaTag2, Limelight MegaTag1 (solves heading from tags, used with 2+ tags), Limelight MegaTag2 (robot yaw in, ambiguity-free single tag)

### Community 63 - "Auto OpModes"
Cohesion: 0.32
Nodes (3): AutoOpModes, Example, trenchNeutralBump

### Community 65 - "Phoenix Pro & FOC"
Cohesion: 0.33
Nodes (7): Swerve closed-loop setup: drive TorqueCurrentFOC (amps), steer Voltage, RemoteCANcoder feedback, Phoenix Pro and FOC, Phoenix Pro features (FOC, TorqueCurrentFOC, fused/synced CANcoder, time-synced signals), Licensing (Phoenix Pro), Phoenix Pro Season Pass and license activation, Self Test Snapshot for hardware faults and Pro license check, Self Test Snapshot

### Community 66 - "Tuner Generator to TunerConstants"
Cohesion: 0.43
Nodes (4): From generator output to `TunerConstants.java`, Pigeon 3.0 swap checklist (mount calibration, CCW+, 10-turn drift), Phoenix Tuner X swerve project generator, TunerConstants (customized generated file)

### Community 67 - "Commands v3 Guide"
Cohesion: 0.29
Nodes (6): Commands v3, Mechanisms (was Subsystem), Sequences and cleanup, Stopping on a condition, Triggers and default commands, Writing a command

### Community 68 - "Swerve Notes Design"
Cohesion: 0.29
Nodes (6): Defense mode removed (code, constants, dpad-up binding, test), Non-goals, Robot updates, Team 334 Swerve Drive Notes (source of this design), Team 334 swerve notes: design (approved 2026-12-12), Vision and heading

### Community 70 - "CI & Formatting"
Cohesion: 0.40
Nodes (4): CI: what runs on a pull request, CI workflow (spotless + build), build CI job (gradlew build, Java 25), spotless CI job

### Community 71 - "Mechanism Command Rules"
Cohesion: 0.40
Nodes (5): AdvancedMechanism (faults and self-check base), Mechanism interface (replaces Subsystem), One command per mechanism (withPriority interrupts), whenExited cleanup (runs on cancel or disable), Disabled behavior (requiring commands canceled, noRequirements keep running)

## Ambiguous Edges - Review These
- `Swerve` → `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)`  [AMBIGUOUS]
  docs/ctre/phoenix6.md · relation: references
- `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)` → `Drive closed loop on TorqueCurrentFOC, steer on Voltage`  [AMBIGUOUS]
  docs/ctre/phoenix6.md · relation: conceptually_related_to
- `R2025 season robot (reference gains and ratios)` → `Elevator drum-rotation and cascade-stage conversion`  [AMBIGUOUS]
  docs/tuning/mechanisms.md · relation: conceptually_related_to

## Knowledge Gaps
- **26 isolated node(s):** `FIRST and WPILib Contributors`, `FORWARD_DYNAMIC`, `FORWARD_QUASISTATIC`, `REVERSE_DYNAMIC`, `REVERSE_QUASISTATIC` (+21 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 235 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **17 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `LimelightHelpers` connect `Limelight NetworkTables Access` to `Constants & Vision Config`, `Swerve Notes Design`, `Limelight Raw Targets`, `Vision Pose Estimator`, `Limelight IMU Data`, `Vision Filters & Heading Gate Docs`, `Limelight Pose Estimates`, `Limelight 3D Pose Getters`, `Limelight Camera`, `Limelight NetworkTables Entries`, `Limelight Config Setters`, `AprilTags & Camera Calibration`, `Limelight MegaTag Estimates`?**
  _High betweenness centrality (0.135) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `LimelightHelpers` (e.g. with `LimelightCamera (optional; MegaTag1 with 2+ tags, else MegaTag2)` and `Optional Limelights feeding the same estimate lists as Photon cameras`) actually correct?**
  _`LimelightHelpers` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `FIRST and WPILib Contributors`, `FORWARD_DYNAMIC`, `FORWARD_QUASISTATIC` to the rest of the system?**
  _26 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Constants & Vision Config` be split into smaller, more focused modules?**
  _Cohesion score 0.06079664570230608 - nodes in this community are weakly interconnected._
- **Why does `Swerve` connect `Swerve Mechanism Core` to `Constants & Vision Config`, `Input Streams & Java Lambdas`, `Logging & SysId Workflow`, `Holonomic & PID Controllers`, `Swerve & Autos Imports`, `Vision Pose Estimator`, `Fault & Utility Tests`, `Gains & Control Requests`, `Limelight 3D Pose Getters`, `Utility OpModes`, `Vendordeps & Fault Alerts`, `Java Basics & Coroutines`, `CTRE Device Fault Checks`, `Debugging Checklist & GC Stats`, `Robot Class & Teleop OpModes`, `Autos & Choreo Trajectories`, `Robot Logs & DataLog`, `CTRE Swerve Requests`, `Pose Solving Strategies`, `Vision Heading Gate`, `Teleop Drive Modes`, `Vision Filters & Heading Gate Docs`, `Field Layouts & Constants`, `Driver Bindings & Swerve SysId`, `Tuner Drivetrain Constants`, `WPILib 2027 Changes`, `Vision Latency & Timestamps`, `SystemCore Onboard IMU`, `Swerve Simulation`, `Tuner Generator to TunerConstants`, `Swerve Notes Design`, `Mechanism Command Rules`?**
  _High betweenness centrality (0.118) - this node is a cross-community bridge._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Swerve` and `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)`?**
  _Edge tagged AMBIGUOUS (relation: references) - confidence is low._
- **What is the exact relationship between `SysIdSwerveTranslationTorqueCurrent (custom Java swerve request the doc cites)` and `Drive closed loop on TorqueCurrentFOC, steer on Voltage`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._