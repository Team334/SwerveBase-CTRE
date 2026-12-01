# SwerveBase-CTRE → WPILib 2027 Migration — Design

Date: 2026-11-28
Project: Team 334 `SwerveBase-CTRE` (Java, CTRE Phoenix 6 swerve)
Starting point: `SwerveBase-CTRE-Imported` (mechanical 2027 import, package rename to `org.wpilib.*` already done, never built)

## Intent

Get the team's swerve base onto WPILib 2027 so it is the foundation for the 2027 season. "Done" for this pass:

- builds (`./gradlew spotlessApply` then `./gradlew build`, tests pass) on GradleRIO `2027.0.0-alpha-8`
- runs in simulation, drivable with a controller, viewable live in AdvantageScope 2027 in the Center/Red coordinate system
- CTRE swerve, Choreo autos, and PhotonVision pose estimation work as they did in 2026
- fully on Commands v3 and `OpModeRobot` (user chose one pass, not "v2 first then v3")

Version pinning is not a goal: the user is fine with alpha/dev vendordeps as long as it builds and works.

## Goals

1. Fix the build blocker and get every vendordep resolving.
2. Port command code from `org.wpilib.command2` to `org.wpilib.command3`.
3. Port `Robot` from `TimedRobot` to `OpModeRobot` with annotated OpModes.
4. Replace Choreo's v2 `AutoFactory`/`AutoChooser` with a v3 auto runner that follows Choreo trajectories.
5. Remove all `SmartDashboard` usage (the class no longer exists in 2027; only `Field2d`/`Mechanism2d` remain in that package).
6. Keep DogLog as the logger; adopt its 2027 tunable and fault/alert APIs where they replace custom code.
7. Move robot poses to the 2027 Center/Red field frame.
8. Sim + AdvantageScope 2027 + Driver Station 2027 work end to end.

## Non-goals

- Pinning stable/beta versions of vendordeps.
- Porting `R2026` (season robot) — only the base.
- New robot features, new subsystems, new autos beyond the existing `example` routine.
- Replacing DogLog with WPILib `Telemetry`/`DataLogManager` (user decision: DogLog 2027 already sits on `org.wpilib.telemetry` and `org.wpilib.tunable`).

## Anti-goals (would make this a failure even if it builds)

- Two command schedulers both owning the drivetrain (rejected Choreo option B).
- Two loggers writing duplicate logs (DogLog + a parallel `DataLogManager`/`Telemetry` setup logging the same keys).
- Robot pose shown in the wrong place in AdvantageScope because robot frame and viewer frame disagree.
- Losing the existing safety/diagnostic behavior: fault logging, self-checks, defense mode, vision rejection of stale estimates.

## Constraints

- WPILib install: `C:\Users\Public\wpilib\2027_alpha7` (JDK at `...\jdk`, javadoc at `...\documentation\java`). Gradle needs `JAVA_HOME` pointed at that JDK when run outside the WPILib VS Code.
- GradleRIO rejects any vendordep whose `wpilibYear` ≠ `2027_alpha7`.
- `SwerveBase-CTRE-Imported/AGENT.md`: no git commands unless explicitly told; run `./gradlew spotlessApply` and `./gradlew build`; keep graphify updated for new/changed files.
- `AGENTS.md` Commands v3 rules: no v2 APIs (`SubsystemBase`, `runOnce()`, command groups, lifecycle overrides); commands are coroutine builders (`run(co -> ...).named(...)`); every loop yields; composition via `coroutine.await`/`fork`/`awaitAll`; cleanup in `onExit`. Never remove current limits/brake config; no blocking I/O in loops.
- ChoreoLib `2027.0.0-alpha-3`'s auto layer (`AutoFactory` etc.) is built on Commands **v2**; its `choreo.Choreo` + trajectory classes do not import command2, so trajectory-only use is safe.
- Epilogue 2027 has no `FileBackend`/`NTEpilogueBackend`/`EpilogueBackend`; `EpilogueConfiguration` only takes a `TelemetryTable`.
- WPILib 2027 alpha7 has **no** `AprilTagFieldLayout` / `AprilTagFields`; field + tag data moved to `org.wpilib.fields.Field` / `Fields` (`Fields.FRC_2026_REBUILT_WELDED`, `Field.setOrigin(...)`, `getTagPose(int)`). JSON poses default to blue-wall origin.

## Approaches considered

### Logging
- **A. Keep DogLog (chosen).** Least churn; DogLog 2027 already wraps WPILib Telemetry/Tunable and offers `logFault`, alerts, `DogLog.tunable(...)`.
- B. Switch to WPILib `Telemetry` + `DataLogManager`. Matches AdvantageScope tutorials, but rewrites every log call. Rejected by user.

### Commands migration order
- A. Build on v2 first, then v3 as a second pass.
- **B. One pass: v3 + `OpModeRobot` (chosen by user).** Touch everything once; accepts that a failed build can come from many changes.

### Choreo under Commands v3
- **A. Trajectory-only Choreo + our own v3 follower (chosen).** `Choreo.loadTrajectory(...)`, sample in a v3 `Coroutine` loop, feed `HolonomicController`. One scheduler. ~50–80 lines replacing `Autos.java`. We own alliance flipping.
- B. Run v2 scheduler alongside v3 just for autos. Rejected: two schedulers both think they own `Swerve`.
- C. Skip autos until Choreo ships v3. Rejected: "working" includes Choreo.

### Where the work lives
- **Chosen by user:** new branch `wpilib-2027` in the `SwerveBase-CTRE` git repo, branched from `fix/faults-vision-defense` (fa69e94, which has the defense-mode/vision work the import was made from). First commit = contents of `SwerveBase-CTRE-Imported` (minus `venv/`, build output) with the 2026 vendordeps removed. Checked out as a git worktree at `GitHub/SwerveBase-CTRE-2027` so the user's current `SwerveBase-CTRE` checkout (and its uncommitted `simgui-ds.json`) is untouched. Commits carry **no** Co-Authored-By line (user instruction). No push unless asked.

## Design

### 1. Build unblock
- `vendordeps/photonlib.json` already has `"wpilibYear": "2027_alpha7"` (user fixed it). If vision misbehaves at runtime, this dev build is the first suspect (fallback: rebuild photonlib from the user's `Photonvision` fork against alpha7).
- `vendordeps/` is never hand-edited (AGENTS.md). If another vendordep problem appears, stop and ask the user.
- Then compile and fix errors file by file. Expect the package-rename import to have left API differences beyond what's listed here.

### 2. Commands v3
- `Swerve extends TunerSwerveDrivetrain implements Mechanism, SelfChecked` (v3 `Mechanism` is an interface, so the CTRE base class stays).
- `AdvancedSubsystem` (currently `extends SubsystemBase`) becomes an abstract class implementing `Mechanism`; keeps its fault/self-check API.
- `SelfChecked`, `SysId`, every `Commands.*` / `.until` / `.andThen` / `parallel` / `sequence` combinator in `Swerve`, `AdvancedSubsystem`, `SelfChecked` → v3 equivalents (`Mechanism.run(...)`, `Coroutine`, `SequentialGroup`, `ParallelGroup`, `Trigger`). SysId uses `org.wpilib.command3.sysid.SysIdRoutine`.
- Controller: `org.wpilib.command3.button.CommandXboxController`.
- `UnitTestingUtil`: `CommandScheduler` calls → v3 `Scheduler` equivalents; all six test classes updated and passing.

### 3. `OpModeRobot`
- `Robot extends OpModeRobot`. Hardware, logging setup, vision, `robotPeriodic`-style work (DogLog timing, file-only switch on FMS, GC stats, fault logger update) move to the equivalent always-running hook.
- OpModes live in `frc.robot` subpackages so they auto-register:
  - `@Teleop` drive OpMode: installs the swerve default drive command and driver bindings (current `configureDriverBindings`).
  - `@Autonomous` OpMode per Choreo routine (replaces `AutoChooser`; the DS OpMode selector *is* the auto chooser). Today: one, `Example`.
  - `@Utility` OpModes for the things that were `SmartDashboard.putData` buttons: wheel radius characterization, chassis MOI, motor max speed/torque, SysId routines, full self-check. (Replaces current `utilityInit`.)
- "Reset Heading" and "Toggle Field Oriented" stay as controller bindings in the teleop OpMode (they were also dashboard buttons; the dashboard copies are dropped).

### 4. Choreo v3 auto runner
- New small class (replaces `Autos.java` body): loads trajectories with `Choreo.loadTrajectory`, returns a v3 `Command` requiring `Swerve` that each loop samples the trajectory at elapsed time and drives via `HolonomicController` (same controller `driveTo` uses).
- Converts samples into the robot's Center/Red frame and flips for alliance (see §6) itself, since Choreo's `AutoFactory` flipping is not used.
- Event markers exposed as v3 `Trigger`s (only if the example trajectory has markers; otherwise leave the hook minimal).
- Keeps `preventChoreoDelay()` class preloading.

### 5. Logging, alerts, tunables (DogLog)
- Every `SmartDashboard` use removed: buttons → OpModes (§3), values → `DogLog.log`.
- Alerts: `FaultsTable`'s hand-rolled NT "Alerts" widget is replaced by WPILib `org.wpilib.util.Alert` (which DogLog's alert logger reads). `FaultLogger`'s public API (`register`, `report`, fault types, DS error/warning reporting) is unchanged so callers don't move.
- Tunables: `HolonomicController` / pose-PID gains become `DogLog.tunable(...)` values so they can be edited in AdvantageScope tuning mode. (My call on which values; others can be added later.)
- Keep `@Logged` Epilogue on `Robot`/`Swerve` as today; it publishes through WPILib Telemetry (its file/NT backends no longer exist).
- File-only on FMS (user choice): when FMS attaches, DogLog switches to `withNtPublish(false)`; Epilogue keeps publishing over NT. The old Epilogue-backend switching code is removed. `RobotTest.fmsFileOnly` is rewritten to assert the DogLog option and re-enabled.

### 6. Field frame: Center/Red
- AdvantageScope 2027 default for FRC fields is "Center/Red (Systemcore)": origin at field center. Robot code publishes poses in that frame so the viewer matches with no preference change.
- Field data: `Constants.FieldConstants` loads `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)` (no 2027 game field exists yet) and calls `setOrigin(...)` to move the origin to field center matching AdvantageScope's Center/Red axes. Test layout `deploy/test-tag-layout.json` path kept via `Field.loadFromFile`.
- Everything that assumes blue-wall origin is converted once, in one place: odometry reset/seed poses, `driveTo` goals, Choreo samples (§4), vision tag poses (from the re-origined `Field`), and alliance logic in `Swerve` (`resetHeading`, operator perspective at lines ~397 and ~682).
- Check: in sim, robot at a known pose shows in the correct spot in AdvantageScope with "Center/Red" selected, and vision estimates land on the odometry pose.

### 7. Vision
- `VisionPoseEstimator` keeps its current behavior (stale-estimate rejection, single-tag std-dev scaling, defense-mode interaction).
- The photonlib build takes `org.wpilib.fields.Field` (`PhotonPoseEstimator(Field, Transform3d)`), so it gets the same re-origined `Field` from `Constants.FieldConstants`.

### 8. Sim / AdvantageScope / Driver Station
- Sim runs via `./gradlew simulateJava`; AdvantageScope connects via "Connect to Simulator"; poses, module states, mechanism data visible under DogLog/NT keys.
- Driver Station 2027: OpModes from §3 appear in the DS selector; joystick data logged (DogLog captures DS/joystick data per its options).

## Left to the builder

- Exact v3 API shapes for each combinator rewrite.
- Order of fixing compile errors.
- Exact `setOrigin` pose for Center/Red (verify against AdvantageScope, not by assumption).
- Whether `OpModeRobot` periodic work goes in `nonePeriodic`/an overridden loop hook or a v3 always-on command.
- Naming of new OpMode classes and the auto-runner class.
- Updating graphify after changes (per `AGENT.md`).

## Risks

- photonlib dev build may hide a binary mismatch → runtime failure in vision.
- Choreo trajectories are authored in blue-wall frame; a wrong transform puts autos in the wrong place.
- One-pass migration: a red build can come from many changes at once.

## Verification

1. `./gradlew spotlessApply` and `./gradlew build` green, all tests pass.
2. `simulateJava`: select teleop OpMode, drive with controller, robot moves correctly in AdvantageScope (Center/Red).
3. Select `Example` auto OpMode: robot follows the Choreo path in sim, for both blue and red alliance.
4. Vision sim: estimates land near odometry pose.
5. Utility OpModes each run without error.
6. A forced fault shows as a WPILib Alert in AdvantageScope.
