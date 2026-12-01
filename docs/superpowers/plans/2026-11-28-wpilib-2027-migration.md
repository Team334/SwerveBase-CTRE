# WPILib 2027 Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** SwerveBase-CTRE builds, tests, and runs in sim on WPILib 2027 alpha-8 with Commands v3, `OpModeRobot`, DogLog, Choreo trajectories, PhotonVision, and the Center/Red field frame.

**Architecture:** One-pass port. `Swerve` implements v3 `Mechanism`; commands are coroutine builders. `Robot extends OpModeRobot`; Driver Station OpModes replace SmartDashboard buttons and the auto chooser. Choreo is used only for trajectory data; a v3 coroutine follows it. All blue-wall → Center/Red conversion lives in one helper, `FieldFrame`.

**Tech Stack:** Java 21 (WPILib JDK), GradleRIO `2027.0.0-alpha-8`, `org.wpilib.command3`, CTRE Phoenix 6 `26.70.0-alpha-2`, ChoreoLib `2027.0.0-alpha-3`, DogLog `2027.3.0`, photonlib dev (alpha-8), JUnit 5.

**Spec:** `docs/superpowers/specs/2026-11-28-wpilib-2027-migration-design.md`

## Global Constraints

- Work only in `C:\Users\Eric\Documents\GitHub\SwerveBase-CTRE-2027` (branch `wpilib-2027`).
- Commits: **no `Co-Authored-By` line**. Never push.
- Gradle from a shell: `export JAVA_HOME=/c/Users/Public/wpilib/2027_alpha7/jdk` first.
- Never hand-edit `vendordeps/*.json`. If a vendordep breaks, stop and ask the user.
- `AGENTS.md` v3 rules: no `SubsystemBase`, `runOnce()`, `SequentialCommandGroup`/`ParallelCommandGroup`, `.withName()`, or `initialize/execute/isFinished/end` overrides. Commands are `mechanism.run(co -> {...}).named("...")` or `Command.noRequirements(co -> {...}).named("...")`. Every loop in a coroutine yields (`co.yield()`, `co.wait`, `co.waitUntil`, `co.await*`, `co.park()`). Cleanup goes in `whenExited(...)` / `whenCanceled(...)`.
- Never remove current limits, brake/coast config, or soft limits. No blocking I/O or heavy allocation in periodic or coroutine loops.
- Javadoc for every 2027 API: `C:\Users\Public\wpilib\2027_alpha7\documentation\java` (search `member-search-index.js`).
- Every task ends with `./gradlew spotlessApply`. Update graphify (`graphify-out/`) for changed files at the end (Task 8).

### Why tasks don't end green

The 2026 `command2` vendordep is gone, so nothing compiles until every file is ported. Until Task 7, each task's check is: **zero compile errors in the files that task owns**, measured with:

```bash
./gradlew compileJava compileTestJava --console=plain 2>&1 | grep "error:" | grep -E "<File1>|<File2>" | sort -u
```
Expected: empty output. New tests written in Tasks 1–6 first run in Task 7.

## Verified 2027 API facts (use these; don't guess)

- v3: `Mechanism` (interface) `run(Consumer<Coroutine>)`, `runRepeatedly(Runnable)`, `setDefaultCommand(Command)`, `idle()`; builder stage `named(String)`, `until(BooleanSupplier)`, `whenExited(Runnable)`, `whenCanceled(Runnable)`, `withPriority(int)`; `Command.noRequirements(Consumer<Coroutine>)`; `Command` has `until`, `withTimeout(Time)`, `andThen`, `alongWith`, `sequence(...)`, `parallel(...)`, `race(...)`, `waitFor(Time)`, `waitUntil(BooleanSupplier)`; `Coroutine`: `yield()`, `wait(Time)`, `waitUntil(...)`, `await(Command)`, `awaitAll(...)`, `awaitAny(...)`, `fork(...)`, `park()`; `Scheduler.getDefault()` with `run()`, `schedule(Command)`, `cancel(Command)`, `cancelAll()`, `isRunning(Command)`, `isScheduledOrRunning(Command)`, `getRunningCommandsFor(Mechanism)`, `addPeriodic(Runnable)`.
- v3 controller: `org.wpilib.command3.button.CommandXboxController(int)`; `RobotModeTriggers.autonomous()/teleop()/utility()/disabled()`.
- v3 SysId: `SysIdRoutine(Config, SysIdRoutine.SysIdMechanism)`; `SysIdMechanism(Consumer<Voltage> drive, Consumer<SysIdRoutineLog> log, Mechanism m)`; `Config(Velocity, Voltage, Time, Consumer)`; `quasistatic(Direction)`, `dynamic(Direction)`.
- OpModes: `OpModeRobot` (`robotPeriodic()`, `nonePeriodic()`, `addPeriodic(Runnable,double)`, `publishOpModes()`, `addAnnotatedOpMode(Class)`); annotated classes (`@Teleop`, `@Autonomous`, `@Utility` from `org.wpilib.opmode`, element `name`) in `frc.robot` or subpackages register automatically. Class must be public, non-abstract, with a public constructor taking nothing or the robot class. `OpMode` lifecycle: `start()`, `periodic()`, `end()`, `close()`, `disabledPeriodic()`; extend `PeriodicOpMode`.
- Field: `org.wpilib.fields.Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`, `Field.loadFromFile(Path)`, `setOrigin(Pose3d)`, `getTagPose(int)`, `getFieldLength()`, `getFieldWidth()`. `AprilTagFieldLayout` no longer exists. photonlib: `PhotonPoseEstimator(Field, Transform3d)`.
- Alerts: `org.wpilib.util.Alert(String group, String text, Alert.Level)`, `set(boolean)`, `setText`; levels `HIGH`, `MEDIUM`, `LOW`. Test via `org.wpilib.simulation.AlertSim.getActive()/getAll()/resetData()` (`AlertInfo.group`, `.text`, `.level`, `.isActive()`).
- Telemetry: DogLog 2027 calls `Telemetry.log`. There is **no** `DogLogOptions.withNtPublish`. Options are `withCaptureDs`, `withLogExtras`, `withCaptureConsole`, `withNtTunables`. Backends: `TelemetryRegistry.registerBackend(String prefix, TelemetryBackend)`, `getBackend(String)`; `org.wpilib.backend.NetworkTablesTelemetryBackend(NetworkTableInstance, String)`, `org.wpilib.backend.DataLogTelemetryBackend(DataLog, String)`, `MultiTelemetryBackend(TelemetryBackend...)`.
- DogLog tunables: `DogLog.tunable(String key, double default)` → `org.wpilib.tunable.TunableDouble` (`get()`).
- CTRE: `SwerveRequest.ApplyFieldSpeeds` → `SwerveRequest.ApplyFieldVelocity`; `ChassisSpeeds` → `ChassisVelocities`.
- Choreo: `Choreo.<SwerveSample>loadTrajectory(String)` → `Optional<Trajectory<SwerveSample>>`; `Trajectory.sampleAt(double t, boolean mirrorForRedAlliance)`, `getInitialSample(boolean)`, `getTotalTime()`, `getPoses()`, `name()`; `SwerveSample` fields `t,x,y,heading,vx,vy,omega,ax,ay,alpha` + module forces, `getPose()`. ChoreoLib's `choreo.auto.*` is v2-only. **Don't import it.**

## Review Focus

1. **Red alliance auto.** The path has to be flipped by Choreo in the blue frame, *then* converted to Center/Red. If the order is reversed, red runs the mirror-image path. Test: `AutosTest.redInitialPoseIsFlippedThenConverted` (Task 6).
2. **Disable or OpMode switch mid-auto.** The auto command is canceled and the drivetrain stops; it doesn't keep its last velocity. Test: `CommandOpModeTest.endCancelsCommand` (Task 7).
3. **Vision in the new frame.** Estimates from the re-origined `Field` agree with odometry in Center/Red coordinates. Test: `VisionPoseEstimatorTest.estimateIsInCenterRedFrame` (Task 1).
4. **FMS attach.** The telemetry backend switches once, not every loop, so there's no allocation per loop. Test: `RobotTest.fmsFileOnlySwitchesOnce` (Task 7).
5. **Faults that clear.** A cleared fault's alert goes inactive, but its "Total Faults" alert stays active. Test: `FaultLoggerTest.clearedFaultAlertInactiveTotalStays` (Task 5).

---

### Task 1: Field frame, field data, vision

**Files:**
- Create: `src/main/java/frc/robot/utils/FieldFrame.java`
- Modify: `src/main/java/frc/robot/Constants.java:70-87` (`FieldConstants`)
- Modify: `src/main/java/frc/robot/utils/VisionPoseEstimator.java` (constructor/`buildFromConstants` params at ~173-215)
- Test: `src/test/java/frc/robot/utils/FieldFrameTest.java` (create), `src/test/java/frc/robot/VisionPoseEstimatorTest.java`

**Interfaces:**
- Produces:
  - `FieldFrame.ORIGIN_BLUE_FRAME : Pose2d`. This is where the Center/Red origin sits in the blue-wall frame: `new Pose2d(L/2, W/2, Rotation2d.k180deg)`, with L/W from the loaded field. The 180° comes from AdvantageScope's doc ("+X facing away from the red alliance wall"). Task 8 verifies it visually; if it's wrong, this constant is the only thing to change.
  - `static Pose2d FieldFrame.toRobotFrame(Pose2d bluePose)`: `bluePose.relativeTo(ORIGIN_BLUE_FRAME)`.
  - `static Rotation2d FieldFrame.toRobotFrame(Rotation2d blueRotation)`.
  - `static Translation2d FieldFrame.rotateVector(double vx, double vy)`: rotates a blue-frame vector into the robot frame (velocity/acceleration).
  - `static SwerveSample FieldFrame.toRobotFrame(SwerveSample blueSample)`: pose, velocities and accelerations converted; `t`, `omega`, `alpha` and module forces unchanged (module forces are robot-relative).
  - `static Rotation2d FieldFrame.operatorForward(Alliance alliance)`: `toRobotFrame(BLUE → kZero, RED → k180deg)`.
  - `Constants.FieldConstants.field : org.wpilib.fields.Field`. Loaded with `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)`, then `setOrigin(new Pose3d(FieldFrame.ORIGIN_BLUE_FRAME))`. The commented test-layout block switches to `Field.loadFromFile(Filesystem.getDeployDirectory().toPath().resolve("test-tag-layout.json"))`.
  - `VisionPoseEstimator` constructor and `buildFromConstants` take `Field` where they took `AprilTagFieldLayout`.

- [ ] **Step 1: Write `FieldFrameTest`**

```java
@Test void centerMapsToOrigin() {
  var p = FieldFrame.toRobotFrame(new Pose2d(L / 2, W / 2, Rotation2d.kZero));
  assertEquals(0, p.getX(), 1e-9); assertEquals(0, p.getY(), 1e-9);
  assertEquals(180, p.getRotation().getDegrees(), 1e-9);
}
@Test void blueCornerMapsToPositiveCorner() {
  var p = FieldFrame.toRobotFrame(Pose2d.kZero);
  assertEquals(L / 2, p.getX(), 1e-9); assertEquals(W / 2, p.getY(), 1e-9);
}
@Test void velocityRotates() {
  var v = FieldFrame.rotateVector(1, 0);
  assertEquals(-1, v.getX(), 1e-9); assertEquals(0, v.getY(), 1e-9);
}
@Test void operatorForwardOpposesByAlliance() {
  assertEquals(180, Math.abs(FieldFrame.operatorForward(Alliance.BLUE)
      .minus(FieldFrame.operatorForward(Alliance.RED)).getDegrees()), 1e-9);
}
```
(`L`, `W` = `Constants.FieldConstants.field.getFieldLength()/getFieldWidth()`.)

- [ ] **Step 2: Implement `FieldFrame` and `FieldConstants.field`** per the Interfaces above.
- [ ] **Step 3: Port `VisionPoseEstimator` to `Field`**. Keep stale-estimate rejection, single-tag std-dev scaling, and filters exactly as they are.
- [ ] **Step 4: Update `VisionPoseEstimatorTest`**. `setupField()` builds a `Field` (test-tag layout or `Field.loadField`, plus `setOrigin` as above) in place of `AprilTagFieldLayout`. Add:

```java
@Test void estimateIsInCenterRedFrame() {
  // sim camera sees tags from a robot at FieldFrame.toRobotFrame(<known blue pose>)
  // assert estimate within 0.1 m / 5° of that robot-frame pose
}
```
Reuse the existing `singleTagEstimate` setup and change only the expected-pose frame.

- [ ] **Step 5: Check this task's files compile**: run the grep command with `FieldFrame|Constants|VisionPoseEstimator`. Expected: empty.
- [ ] **Step 6: Commit**: `git commit -m "Move field to org.wpilib.fields.Field with Center/Red origin"`

---

### Task 2: v3 command library (`frc.lib`)

**Files:**
- Modify: `src/main/java/frc/lib/subsystem/SelfChecked.java`, `AdvancedSubsystem.java`, `src/main/java/frc/lib/SysId.java`, `src/main/java/frc/lib/util/UnitTestingUtil.java`
- Test: `src/test/java/frc/lib/AdvancedSubsystemTest.java`

**Interfaces:**
- Produces:
  - `SelfChecked extends Mechanism`. `default Command selfCheck()` returns `idleFor(Seconds.of(0))`, or `run(co -> {}).named(getName() + " Self Check")`, i.e. finishes immediately. **Delete `shiftSequence`.** It existed only to work around v2 group timing. If a caller depends on it, replace the call with `co.yield()` between the awaited checks.
  - `abstract class AdvancedSubsystem implements SelfChecked, AutoCloseable`. Same public API as today (`currentCommandName()`, `addFault`, `clearFaults`, `getFaults`, `hasFault`, `hasError`, `fullSelfCheck()`, `periodic()`, `close()`). The constructor registers `periodic()` with `Scheduler.getDefault().addPeriodic(this::periodic)`, since v3 has no subsystem periodic. `currentCommandName()` uses `getRunningCommands()` and returns `"None"` when the list is empty.
  - `final Command fullSelfCheck()`: `run(co -> { clearFaults(); co.await(selfCheck().until(this::hasError)); }).named(getName() + " Self Check")`.
  - `SysId.fullRoutine(String name, SysIdRoutine routine) : Command`. Awaits quasistatic forward, then reverse, then dynamic forward, then reverse, with `co.wait(Seconds.of(1))` between them; named `name + " SysId"`. **Delete `displayRoutine`** (no SmartDashboard).
  - `UnitTestingUtil`: same method names and signatures, with `CommandScheduler.getInstance()` → `Scheduler.getDefault()`. `reset()` calls `Scheduler.getDefault().cancelAll()`. Drop `unregisterAllSubsystems` (no v3 equivalent).

- [ ] **Step 1: Update `AdvancedSubsystemTest`** to v3. Keep every existing test name and assertion. `selfCheckFinish` asserts that `fullSelfCheck()` finishes (`Scheduler.getDefault().isRunning(cmd)` is false after `runToCompletion`). `currentCommandName` asserts the running command's name, then `"None"`.
- [ ] **Step 2: Port the four lib files** per the Interfaces above.
- [ ] **Step 3: Check this task's files compile**: grep with `SelfChecked|AdvancedSubsystem|SysId|UnitTestingUtil|AdvancedSubsystemTest`. Expected: empty.
- [ ] **Step 4: Commit**: `git commit -m "Port frc.lib to Commands v3"`

---

### Task 3: `Swerve` on Commands v3

**Files:**
- Modify: `src/main/java/frc/robot/subsystems/Swerve.java`
- Test: `src/test/java/frc/robot/SwerveDefenseModeTest.java`, plus a new test in it

**Interfaces:**
- Consumes: `FieldFrame.operatorForward`, `FieldFrame.toRobotFrame` (Task 1); `SelfChecked`, `SysId.fullRoutine` (Task 2).
- Produces (same names as today, now v3 `Command`):
  - `class Swerve extends TunerSwerveDrivetrain implements SelfChecked` (`SelfChecked extends Mechanism`). Register `periodic()` with `Scheduler.getDefault().addPeriodic(this::periodic)` in the constructor.
  - `toggleFieldOriented()`, `brake()`, `resetHeading()`, `drive(InputStream, InputStream, InputStream)`, `driveFacing(InputStream, InputStream, Supplier<Rotation2d>)`, `driveTo(Pose2d)`, `driveTo(Supplier<Pose2d>)`, `calculateMOI()`, `calculateMotorMaxSpeedAndTorque()`, `wheelRadiusCharacterization()`, `selfCheck()`, `fullSelfCheck()`.
  - `Command defenseModeToggle()`: moved out of `Robot`'s `StartEndCommand`. `run(co -> { setDefenseMode(true); co.park(); }).whenExited(() -> setDefenseMode(false)).named("Defense Mode")`.
  - `Command translationSysId()`, `steerSysId()`, `rotationSysId()`: return `SysId.fullRoutine(...)` for the three existing routines, now built with v3 `SysIdRoutine` / `SysIdMechanism(..., this)`.
  - `followTrajectory(SwerveSample)` and `followTrajectoryFacing(...)` are unchanged. They take samples that are **already in the robot frame**.
  - Commands that were `ignoringDisable(true)` (`resetHeading`, `calculateMOI`) run while disabled. Override `controllableDuringDisabled()` only if needed; otherwise make them `Command.noRequirements(...)`.
  - Alliance logic at ~397 and ~682 uses `FieldFrame.operatorForward(alliance)`.
  - `ApplyFieldSpeeds` → `ApplyFieldVelocity`.
  - `currentCommandName()` follows the same rule as `AdvancedSubsystem`.
  - The `.beforeStarting(() -> isOpenLoop = true)` that `Robot` added to drive becomes the first line inside `drive`'s coroutine.

- [ ] **Step 1: Add to `SwerveDefenseModeTest`**

```java
@Test void defenseModeToggleRestoresOnCancel() {
  var cmd = _swerve.defenseModeToggle();
  UnitTestingUtil.run(cmd);
  assertTrue(_swerve.isDefenseMode());
  Scheduler.getDefault().cancel(cmd);
  UnitTestingUtil.fastForward(1);
  assertFalse(_swerve.isDefenseMode());
}
```
- [ ] **Step 2: Port `Swerve.java`** per the Interfaces above. Each v2 combinator becomes a coroutine. `wheelRadiusCharacterization`'s `parallel(sequence(...), sequence(waitSeconds(1.5), ...), run(...))` becomes `co.awaitAll(...)` or a `fork` of the same parts. Keep all math, current limits and requests unchanged.
- [ ] **Step 3: Check this task's files compile**: grep with `Swerve.java|SwerveDefenseModeTest`. Expected: empty.
- [ ] **Step 4: Commit**: `git commit -m "Port Swerve to Commands v3 Mechanism"`

---

### Task 4: Tunable pose gains

**Files:**
- Modify: `src/main/java/frc/robot/utils/HolonomicController.java:53-75` and the method `Swerve`'s `driveTo`/trajectory loop calls each cycle

**Interfaces:**
- Produces: `HolonomicController` creates, once in its constructor, `DogLog.tunable("Tuning/Pose Translation kP", <Constants value>)`, then `kD`, `Pose Rotation kP`, `kD`. Defaults come from `SwerveConstants.poseTranslationalkP/kD` and `poseRotationkP/kD`. Each call to the existing per-cycle calculate method reads `.get()` and calls `setPID` on `_xController`/`_yController`/`_headingController` **only when a value changed** (compare against the last value; no allocation).

- [ ] **Step 1: Implement** per the Interfaces above.
- [ ] **Step 2: Check this file compiles**: grep with `HolonomicController`. Expected: empty.
- [ ] **Step 3: Commit**: `git commit -m "Make pose PID gains DogLog tunables"`

---

### Task 5: Faults through WPILib `Alert`

**Files:**
- Modify: `src/main/java/frc/lib/fault/FaultLogger.java:59-152`, `src/main/java/frc/lib/fault/FaultsTable.java`
- Test: `src/test/java/frc/lib/FaultLoggerTest.java`

**Interfaces:**
- Produces:
  - `FaultsTable` keeps only `record Fault(String description, FaultType type)` and `enum FaultType {INFO, WARNING, ERROR}`. Remove the NT table class body, constructor and `set()`. The class name stays so existing imports keep working.
  - `FaultLogger`: every public method is unchanged. Internally it keeps `Map<Fault, Alert>` for the `"Active Faults"` group and another for `"Total Faults"`, creating an `Alert` the first time a fault is seen. Mapping: `ERROR → HIGH`, `WARNING → MEDIUM`, `INFO → LOW`. `update()` sets active alerts to match `activeFaults`; total alerts stay `true` once seen. `clear()` / `unregisterAll()` close and remove alerts. DS error/warning reporting stays as is.

- [ ] **Step 1: Add to `FaultLoggerTest`** (`AlertSim.resetData()` in setup):

```java
@Test void clearedFaultAlertInactiveTotalStays() {
  var cond = new AtomicBoolean(true);
  FaultLogger.register(cond::get, "Test Fault", FaultType.ERROR);
  FaultLogger.update();
  assertTrue(activeAlert("Active Faults", "Test Fault"));
  cond.set(false); FaultLogger.update();
  assertFalse(activeAlert("Active Faults", "Test Fault"));
  assertTrue(activeAlert("Total Faults", "Test Fault"));
}
// helper: AlertSim.getAll() any match group+text && isActive()
```
Keep the existing 5 tests, updated for the new internals.
- [ ] **Step 2: Implement** per the Interfaces above.
- [ ] **Step 3: Check this task's files compile**: grep with `FaultLogger|FaultsTable`. Expected: empty.
- [ ] **Step 4: Commit**: `git commit -m "Publish faults as WPILib Alerts"`

---

### Task 6: Choreo v3 auto runner

**Files:**
- Modify (rewrite): `src/main/java/frc/robot/commands/Autos.java`
- Test: `src/test/java/frc/robot/AutosTest.java` (create)

**Interfaces:**
- Consumes: `Swerve.followTrajectory(SwerveSample)`, `Swerve.resetPose(Pose2d)`, `Swerve.getPose()`; `FieldFrame.toRobotFrame(SwerveSample)` and `toRobotFrame(Pose2d)`.
- Produces:
  - `Autos(Swerve swerve)`.
  - `Command Autos.followTrajectory(String name, boolean resetOdometry)`: `_swerve.run(co -> {...}).named("Follow " + name)`. It loads once with `Choreo.loadTrajectory(name)`, outside the loop. If the trajectory is empty: `FaultLogger.report("Missing trajectory " + name, ERROR)` and return. `isRed` is `MatchState.getAlliance()` equal to `Alliance.RED`, read once at start. If `resetOdometry`, it resets to `toRobotFrame(traj.getInitialSample(isRed).getPose())`. The loop runs `while (elapsed < traj.getTotalTime())`: `sampleAt(elapsed, isRed)` → `FieldFrame.toRobotFrame` → `_swerve.followTrajectory`, then `co.yield()`. `whenExited` sets the swerve to idle/brake so it stops. It logs the same 4 `Auto/Current Trajectory*` DogLog keys as today; the pose array is converted to the robot frame.
  - `static Pose2d Autos.initialPose(Trajectory<SwerveSample> traj, boolean isRed)`: the reset-pose math, pulled out so it can be tested.
  - `Command Autos.example()`: `followTrajectory("example", true)`.
  - Event markers: the existing `example.traj` has none (check `src/main/deploy/choreo`). Skip markers. If they're needed later, add `Trigger`s then.

- [ ] **Step 1: Write `AutosTest`**

```java
@Test void redInitialPoseIsFlippedThenConverted() {
  var traj = Choreo.<SwerveSample>loadTrajectory("example").orElseThrow();
  var red = Autos.initialPose(traj, true);
  var expected = FieldFrame.toRobotFrame(traj.getInitialSample(true).orElseThrow().getPose());
  assertEquals(expected, red);
  assertNotEquals(Autos.initialPose(traj, false), red);
}
```
If `example.traj` doesn't exist in `src/main/deploy/choreo`, stop and ask the user for a trajectory. Don't invent one.
- [ ] **Step 2: Implement `Autos`** per the Interfaces above.
- [ ] **Step 3: Check this task's files compile**: grep with `Autos`. Expected: empty.
- [ ] **Step 4: Commit**: `git commit -m "Follow Choreo trajectories with a v3 coroutine"`

---

### Task 7: `OpModeRobot`, OpModes, file-only telemetry: first green build

**Files:**
- Modify: `src/main/java/frc/robot/Robot.java`, `src/main/java/frc/robot/Main.java` (only if `RobotBase.startRobot` changed)
- Create: `src/main/java/frc/robot/opmodes/CommandOpMode.java`, `TeleopDrive.java`, `AutoOpModes.java`, `UtilityOpModes.java`
- Test: `src/test/java/frc/robot/RobotTest.java` (rewrite, remove `@Disabled`), `src/test/java/frc/robot/opmodes/CommandOpModeTest.java` (create)

**Interfaces:**
- Consumes: everything from Tasks 1–6.
- Produces:
  - `Robot extends OpModeRobot`, constructors `Robot()` / `Robot(NetworkTableInstance)`, with `super(Constants.robotPeriod.in(Seconds))`. Package-visible getters `Swerve swerve()` and `Autos autos()` for OpModes. The constructor does logger setup (`DogLog.setOptions(... withCaptureDs(true).withNtTunables(true))`, `setPdh`), `Epilogue.bind(this)`, `SignalLogger.start()`, `FaultLogger.setup`, `addPeriodic(FaultLogger::update, 1)`, driver bindings and the swerve default drive command (as today, v3 controller), plus `ClassPreloader.preload(...)`. **Drop** the `IterativeRobotBase.m_watchdog` reflection and `CommandScheduler.setPeriod`, since neither exists under `OpModeRobot`.
  - `robotPeriodic()`: DogLog timing, `Scheduler.getDefault().run()`, `_gcStatsCollector`, FMS file-only check.
  - Bindings: `x` → `brake()` while held, `a` → `toggleFieldOriented()`, `y` → `resetHeading()`, `povUp().toggleOnTrue(swerve.defenseModeToggle())`.
  - `private void setFileOnly(boolean fileOnly)`. When `fileOnly`: `TelemetryRegistry.registerBackend("", new DataLogTelemetryBackend(DataLogManager.getLog(), ""))`. Otherwise: `MultiTelemetryBackend(new NetworkTablesTelemetryBackend(_ntInst, ""), new DataLogTelemetryBackend(...))`. It's called once in the constructor with `false`, and once with `true` the first time `RobotState.isFMSAttached()` is seen (guard with the existing `_fileOnlySet` flag). **This replaces the user's "DogLog-only NT off" choice, which DogLog 2027 can't do.** Confirm with the user before starting this task.
  - `abstract class CommandOpMode extends PeriodicOpMode`, constructor `CommandOpMode(Command command)`. `start()` calls `Scheduler.getDefault().schedule(command)`; `end()` calls `Scheduler.getDefault().cancel(command)`.
  - `@Teleop(name = "Drive") public class TeleopDrive extends PeriodicOpMode`, constructor `(Robot robot)`, no body: the default command already drives.
  - `AutoOpModes`: `@Autonomous(name = "Example") public static class Example extends CommandOpMode`, constructor `(Robot r)` → `super(r.autos().example())`.
  - `UtilityOpModes` (each `@Utility`, `public static class ... extends CommandOpMode`, constructor `(Robot r)`):
    - "Self Check": awaits `swerve.fullSelfCheck()` with a `DataLogManager.log` before and after.
    - "Clear Faults"
    - "Reset Pose": resets to `Pose2d.kZero`.
    - "Wheel Radius Characterization"
    - "Calculate Chassis MOI"
    - "Calculate Motor Max Speed And Torque"
    - "SysId Translation", "SysId Steer", "SysId Rotation"
  - The old `utilityInit()` body moves into the matching utility OpMode or is deleted.

- [ ] **Step 1: Confirm the telemetry-backend approach with the user** (see `setFileOnly` above). Only then continue.
- [ ] **Step 2: Write `CommandOpModeTest`**

```java
@Test void endCancelsCommand() {
  var cmd = Command.noRequirements(co -> co.park()).named("Park");
  var op = new CommandOpMode(cmd) {};
  op.start(); UnitTestingUtil.fastForward(1);
  assertTrue(Scheduler.getDefault().isRunning(cmd));
  op.end(); UnitTestingUtil.fastForward(1);
  assertFalse(Scheduler.getDefault().isRunning(cmd));
}
```
- [ ] **Step 3: Rewrite `RobotTest`** (remove `@Disabled`):

```java
@Test void fmsFileOnlySwitchesOnce() {
  assertInstanceOf(MultiTelemetryBackend.class, TelemetryRegistry.getBackend(""));
  DriverStationSim.setFmsAttached(true); DriverStationSim.notifyNewData();
  _robot.robotPeriodic();
  var after = TelemetryRegistry.getBackend("");
  assertInstanceOf(DataLogTelemetryBackend.class, after);
  _robot.robotPeriodic();
  assertSame(after, TelemetryRegistry.getBackend(""));
}
```
- [ ] **Step 4: Implement `Robot` and the OpModes** per the Interfaces above.
- [ ] **Step 5: Full build**: `./gradlew spotlessApply && ./gradlew build`. Expected: `BUILD SUCCESSFUL`, with every test passing, including all new tests from Tasks 1–7. Fix failures in the task that owns the file; don't loosen any assertion.
- [ ] **Step 6: Commit**: `git commit -m "Run robot on OpModeRobot with DS OpModes"`

---

### Task 8: Sim verification and graphify

**Files:**
- Modify: `src/main/java/frc/robot/utils/FieldFrame.java` (only if Step 3 shows the origin rotation is wrong)
- Modify: `graphify-out/` (regenerate)

- [ ] **Step 1: Start sim**: `./gradlew simulateJava`. Expected: robot code starts with no exception in the console.
- [ ] **Step 2: OpModes show up**: in the sim DS, the Teleop list has "Drive", Auto has "Example", and Utility has the 9 OpModes from Task 7. If any are missing, call `publishOpModes()` at the end of the `Robot` constructor and re-check. If nested classes still aren't found, move them to top-level classes.
- [ ] **Step 3: Frame check in AdvantageScope 2027**: Connect to Simulator and open a 2D Field (2026 Rebuilt) with coordinate system "Center/Red". Run "Reset Pose" (→ `Pose2d.kZero`). The robot should be drawn at field center. Drive forward with blue alliance selected: the robot moves away from the blue driver station. If it moves toward it, flip `ORIGIN_BLUE_FRAME`'s rotation to `kZero`, rerun `FieldFrameTest` (update its expectations to match), and commit.
- [ ] **Step 4: Auto**: select "Example", enable, and watch the robot follow `Auto/Current Trajectory`. Repeat with the red alliance; the path should be mirrored onto the red side.
- [ ] **Step 5: Vision**: with the sim camera on, `VisionPoseEstimator` estimates land on the odometry pose (within about 0.2 m).
- [ ] **Step 6: Tunables**: in AdvantageScope tuning mode, editing `Tuning/Pose Translation kP` changes the value the robot uses (check the `driveTo` response).
- [ ] **Step 7: Alerts**: "Clear Faults" works, and a forced fault (e.g. unplug a sim device via a test toggle, or `FaultLogger.report`) shows in the Alerts view.
- [ ] **Step 8: Update graphify**: run `/graphify` on the project (per `AGENTS.md`). Then `git add graphify-out && git commit -m "Update graphify for 2027 port"`.
- [ ] **Step 9: Report to the user**: results of Steps 1–7, plus anything that failed.
