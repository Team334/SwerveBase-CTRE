# Logging and debugging

You can't pause a robot mid-match to look at its variables, so you read **logs**: files the robot
writes while it runs. This page covers the loggers, where their files go, fault alerts, and the
tools for finding bugs, and ends with a "the robot did something weird" checklist.

!!! warning "Pre-release software"
    Checked against WPILib `2027.0.0-alpha-8`, DogLog `2027.4.0`, Phoenix 6 `26.70.0-alpha-2` and
    AdvantageScope `v27.0.0-alpha-6`. Logging APIs changed a lot in 2027 and may change again.

## The logs at a glance

| Logger | Records | Goes to | Open with |
|---|---|---|---|
| DogLog | values you log with `DogLog.log`, timing, faults, Driver Station data, PDH | NetworkTables `/Telemetry/...` and the `.wpilog` | AdvantageScope |
| Epilogue | fields and methods marked `@Logged` | NetworkTables `/Telemetry/Robot/...` and the `.wpilog` | AdvantageScope |
| `DataLogManager` | every NetworkTables change, console output, `messages` | the `.wpilog` | AdvantageScope |
| CTRE `SignalLogger` | every CTRE status signal on the CAN buses, plus custom values | a `.hoot` file | AdvantageScope or Phoenix Tuner X |

**NetworkTables** (NT) is the live link between robot and laptop. The `.wpilog` is the file on the
robot. Anything sent to NT also lands in the `.wpilog`, because `DataLogManager` records "all
NetworkTables value changes" by default. In the file, NT keys get an `NT:` prefix, so the live key
`/Telemetry/Swerve/Pose` is `NT:/Telemetry/Swerve/Pose` in the log.

## Where the files are

Both log files follow the same rule on SystemCore. From the `DataLogManager` (alpha-8) and
`SignalLogger` (26.70) javadocs: a `logs` folder on the first USB flash drive found, or
`/home/systemcore/logs` if there is none.

- `.wpilog` files are named `WPILIB_yyyyMMdd_HHmmss.wpilog` (UTC) once the Driver Station connects,
  with the event and match added at competition. Old non-match logs are deleted when space runs
  low; match logs are kept. You don't start `DataLogManager` yourself: DogLog starts it when it
  loads.
- `.hoot` files are renamed during a match "to include the event name, match type, and match
  number". In simulation they go to a `logs` folder in the working directory.

To get them off the robot, pull the USB drive, or use AdvantageScope's **File > Download Logs...**
("Log downloading is supported on Systemcore and the roboRIO"). **Plug a USB drive into SystemCore
at every event.** See also [SystemCore](systemcore/overview.md).

## DogLog

[DogLog](https://doglog.dev) is a small logging library. In 2027 it sits on WPILib's new Telemetry
API (see [What changed in WPILib 2027](systemcore/wpilib-2027.md)).

### Logging a value

```java
DogLog.log("Swerve/Pose", state.Pose);                  // a Pose2d
DogLog.log("Is " + camName + " Connected", _camera.isConnected());
DogLog.log("Swerve/Accepted Estimates", poses);         // a Pose3d[]
```

`log` has overloads for `boolean`, `double`, `long`, `String`, enums, records, arrays of these, and
WPILib geometry types (anything struct-serializable, like `Pose2d` and `ChassisVelocities`). A
`double` can take a unit string: `DogLog.log(key, value, "volts")`. Slashes in the key make folders.

### Options, set in `Robot`'s constructor

```java
DogLog.setOptions(DogLog.getOptions().withCaptureDs(true).withNtTunables(true));
DogLog.setPdh(_pdh);
```

| Option | DogLog default | This repo | Meaning |
|---|---|---|---|
| `captureDs` | off | **on** | save enable state and joystick inputs to the log (can't be turned off once on) |
| `logExtras` | on | on | PDH data, radio status, metadata |
| `captureConsole` | on | on | save console output to the log |
| `ntTunables` | on unless the FMS is attached | **always on** | read tunable values from NT |

`setPdh` gives DogLog the REV PDH, so battery voltage and channel currents are logged under
`SystemStats/PowerDistribution/...` (`Voltage`, `ChannelCurrent`, `TotalCurrent`, ...).

!!! warning "Tunables stay live in matches"
    DogLog's default ignores NT tunable changes when the FMS is attached, "to make robot behavior
    more deterministic". This repo turns that off with `withNtTunables(true)`. A value you changed
    from a laptop stays in effect, even in a match, until robot code restarts.

### Timing a block of code

```java
public void periodic() {
  DogLog.time("Timing/Swerve/periodic()");
  // ... work ...
  DogLog.timeEnd("Timing/Swerve/periodic()");
}
```

`timeEnd` logs the time since the matching `time` call, in seconds. See [Loop timing](#loop-timing)
for the keys this repo logs.

### Tunables

A **tunable** is a value you can change from a laptop while the robot runs, without redeploying:

```java
// frc/robot/utils/HolonomicController.java
private final TunableDouble _translationkP =
    DogLog.tunable(
        "Tuning/Pose Translation kP",
        SwerveConstants.poseTranslationalkP.in(MetersPerSecond.per(Meter)));
// later: _translationkP.get()
```

Tunables appear in NT under `/Tunables/...`. AdvantageScope's **Tuning Mode** edits them ("the robot
code must support receiving gains via NetworkTables", which DogLog does). Create each tunable
**once**, as a field. Never create one inside a command factory or an OpMode constructor, which can
run many times. When you're done tuning, copy the final number into `Constants`.

## Epilogue

**Epilogue** is WPILib's annotation logger. You mark fields or methods with `@Logged` and it logs
them every loop, no log calls needed. `Robot` uses the opt-in strategy, so only marked members are
logged:

```java
@Logged(strategy = Strategy.OPT_IN)
public class Robot extends OpModeRobot {
  @Logged(name = "Swerve")
  private final Swerve _swerve = TunerConstants.createDrivetrain();
  // ...
}
```

Inside `Swerve`, fields like `@Logged(name = "Is Field Oriented")` and methods like
`currentCommandName()` (`@Logged(name = "Current Command")`) show up under `Robot/Swerve/...`.

`Epilogue.bind(...)` only accepts a `TimedRobot`, and `Robot` is an `OpModeRobot`, so the
constructor updates it by hand every loop:

```java
addPeriodic(() -> Epilogue.update(this), getPeriod());
```

Use Epilogue for state that already lives in a field (flags, settings, sub-objects). Use DogLog for
values computed inside a method, arrays of poses, and timing. To log a new mechanism, add
`@Logged(name = "Intake")` to its field in `Robot` and `@Logged(name = "...")` to what you want
inside it.

## At a match: DogLog goes file-only

When the FMS is attached, `Robot.robotPeriodic()` sends DogLog's keys only to the log file, to save
field network bandwidth:

```java
if (RobotState.isFMSAttached() && !_fileOnlySet) {
  TelemetryRegistry.registerBackend(
      Epilogue.getConfig().root, TelemetryRegistry.getBackend(""));
  TelemetryRegistry.registerBackend(
      "", new DataLogTelemetryBackend(DataLogManager.getLog(), "NT:/Telemetry"));
  _fileOnlySet = true;
}
```

The first call keeps Epilogue's `Robot/...` keys on NetworkTables. The second sends everything else
(DogLog's keys) straight into the `.wpilog`, under the same `NT:/Telemetry/...` names they had
before, so AdvantageScope layouts keep working. `RobotTest.fmsFileOnlySwitchesOnce` checks this.

`FaultLogger` also stops updating its alerts while the FMS is attached ("don't log to NT if there is
a match going on (just use doglog)"). So during a match the dashboard shows Epilogue values, but not
DogLog values or new faults. Read the log afterward; faults are still in `Faults/Active`.

## CTRE SignalLogger and hoot files

`Robot`'s constructor calls `SignalLogger.start()`. CTRE then records every status signal from every
CTRE device (position, velocity, current, temperature, faults...) into a `.hoot` file, plus anything
written with `SignalLogger.writeString(...)` or `writeDouble(...)`, like the SysId `state` string.

Use hoot files for motor-level questions: was the drive motor current-limited, did a CANcoder drop
out, how hot did the steer motors get. Two ways to read one:

- **AdvantageScope** opens `.hoot` files directly. It decodes them with CTRE's `owlet` tool and asks
  you to accept CTRE's license agreement first. Logs without Phoenix Pro devices show a
  "Limited Signals Available" notice.
- **Phoenix Tuner X**'s Log Extractor converts them to `.wpilog`. See
  [Phoenix Tuner X](ctre/tuner-x.md) and [CTRE Phoenix 6](ctre/phoenix6.md).

## Faults and alerts

`frc.lib.fault.FaultLogger` watches for problems and turns them into **Alerts**, WPILib's
persistent warnings that dashboards show.

**Registering.** Hardware gets a `register` overload that checks its fault signals:

```java
FaultLogger.register(getPigeon2());            // hardware, boot-while-enabled, undervoltage
FaultLogger.register(TunerConstants.kCANBus);  // also logs CANBus/<name>/Utilization and errors
```

There are overloads for `TalonFX`, `CANcoder`, `Pigeon2`, `PhotonCamera` (disconnected) and
`CANBus`. For anything else, register a condition:

```java
FaultLogger.register(
    () -> !_connected, "Limelight " + name + "- Disconnected.", FaultType.ERROR);
```

or report a one-time event with `FaultLogger.report("Wheel Radius Inches: " + r, FaultType.INFO)`.

**Polling.** `Robot` runs `addPeriodic(FaultLogger::update, 1)`, so faults are checked once per
second, not every loop. Each new fault is printed with a `[Fault Logger]` prefix (errors and
warnings as Driver Station messages, info to the console). It is also passed to
`DogLog.logFault(name, null)`, which logs `Faults/Active`, `Faults/Seen` and `Faults/Counts/<fault>`
(the `null` means DogLog makes no alert of its own).

**Alerts.** Faults appear in two alert groups:

- **Active Faults**: faults happening right now.
- **Total Faults**: everything since code started, or since the last clear.

`ERROR` maps to a HIGH alert, `WARNING` to MEDIUM and `INFO` to LOW. A one-time `report` is active
for one poll, then stays only under Total Faults. Mechanisms built on `AdvancedMechanism` (and
`Swerve`) also have their own group, `<mechanism> Faults`, filled by `addFault(...)`.

**Utility OpModes** (in the Driver Station's Utility list):

- **Self Check** runs `Swerve.fullSelfCheck()`: it clears the mechanism's faults, runs its
  `selfCheck()`, and stops early if an `ERROR` is added. Right now Swerve's per-module checks are
  empty placeholders, so this mostly proves the plumbing.
- **Clear Faults** calls `FaultLogger.clear()`, which empties Active and Total. A registered
  condition that is still true comes back at the next poll. It doesn't touch `Swerve Faults`; Self
  Check clears that.

## AdvantageScope

AdvantageScope comes with the WPILib installer. It reads `.wpilog` and `.hoot` files and live data:

- **File > Connect to Robot** or **Connect to Simulator** for live NT data.
- **File > Open Log** for a `.wpilog` or `.hoot` file; **File > Download Logs...** to pull files from
  SystemCore.
- **3D Field**: drag in `Swerve/Pose`, `Swerve/Accepted Estimates`, `Swerve/Detected Tags` or
  `Auto/Current Trajectory`. Set **App > Show Preferences > Coordinate System** to
  **Center/Red (Systemcore)** to match this robot. If poses look mirrored or rotated, check that
  setting first ([Autos with Choreo](guides/autos-choreo.md) troubleshooting).
- **Tuning Mode** for tunables (above).

## Simulation as a debugger

`./gradlew simulateJava` runs the real robot code on your laptop with the sim GUI (see
[This codebase](guides/overview.md) and [Set up your computer](start/setup.md)). In sim:

- CTRE devices are simulated by Phoenix; `Swerve` steps them in a 200 Hz `Notifier`.
- PhotonVision's `VisionSystemSim` (built in `Swerve`'s constructor) renders the field's tags into
  each camera in `_cameras` from the simulated pose, so the whole vision pipeline runs: estimates,
  filters and fusion.
- Every logger runs, so AdvantageScope shows the same keys as on the real robot.

Sim is great for logic bugs (wrong command, wrong frame, wrong sign). It can't find hardware bugs
(loose wires, CAN dropouts, a slipping belt).

## Unit tests

Unit tests run pieces of robot code with no robot. `./gradlew test` runs them all, and
`./gradlew build` runs them too. Tests live in `src/test/java`, mostly in the same packages as the
code they test.

`frc.lib.util.UnitTestingUtil` sets up the simulated robot:

| Method | Does |
|---|---|
| `setupTests()` | starts the HAL, makes a fresh NT instance, enables the simulated DS, turns DogLog off, sets up `FaultLogger` |
| `reset(closeables...)` | cancels commands, closes what you pass, clears `FaultLogger`; call it in `@AfterEach` |
| `fastForward(ticks)` / `fastForward(time)` | runs the scheduler and steps sim time 20 ms per tick |
| `run(cmd)`, `run(cmd, ticks)`, `run(cmd, time)` | schedules a command and runs it |
| `runToCompletion(cmd)` | runs until the command ends (careful with commands that never end) |

A real example, from `src/test/java/frc/lib/FaultLoggerTest.java`:

```java
@BeforeEach
public void setup() {
  setupTests();
  AlertSim.resetData();
}

@AfterEach
public void close() {
  reset();
}

@Test
public void conditionFaultActivatesAndClears() {
  boolean[] flag = {false};
  FaultLogger.register(() -> flag[0], "cond", FaultType.WARNING);
  var fault = new Fault("cond", FaultType.WARNING);

  flag[0] = true;
  FaultLogger.update();
  assertTrue(FaultLogger.activeFaults().contains(fault));

  flag[0] = false;
  FaultLogger.update();
  assertTrue(FaultLogger.activeFaults().isEmpty());
  assertTrue(FaultLogger.totalFaults().contains(fault));
}
```

Other good examples: `AdvancedMechanismTest` (self check with `runToCompletion`),
`SwerveHeadingGateTest` (vision heading rules), `VisionPoseEstimatorTest` (filters and
disambiguation), `AutosTest` (red-alliance flipping) and `RobotTest` (simulating an FMS with
`DriverStationSim.setFmsAttached(true)`). When you fix a bug, add a test that would have caught it.

## Loop timing

The robot loop runs every 20 ms (`Constants.robotPeriod`). If one loop takes longer, everything
after it is late: driving gets jerky and commands lag.

| Key | Measures |
|---|---|
| `Timing/Robot/Full Loop` | time from the end of one loop to the end of the next; should sit near 0.02 s |
| `Timing/Robot/robotPeriodic()` | time spent in `robotPeriodic()` |
| `Timing/Swerve/periodic()` | time spent in `Swerve.periodic()` (vision updates and fusion, IMU logging) |
| `Timing/FaultLogger/update()` | the once-a-second fault poll |
| `GC/GCTime`, `GC/GCCounts` | Java garbage collection time (seconds) and count since the last loop (`GcStatsCollector`) |

When a loop runs long, `OpModeRobot` raises a MEDIUM alert `Loop time of "0.02"s overrun` and prints
to the console how long each part took (`robotPeriodic()`, `simulationPeriodic()`, ...). Common causes are blocking calls in a loop (config
`apply`, `Thread.sleep`, file I/O), creating lots of objects every loop (which triggers garbage
collection), or slow work at auto start. AGENTS.md bans blocking I/O in `periodic()` and coroutine
loops for this reason.

## The robot did something weird: checklist

1. **Write down when.** Match number, or the time and what the driver did.
2. **Get the files.** The `.wpilog` and `.hoot` from the USB drive or **File > Download Logs...**.
   A `.wpilog` from a run where the Driver Station never connected keeps its temporary
   `WPILIB_TBD_...` name and is deleted at the next startup, so copy it before restarting code.
3. **Find the moment.** Open the `.wpilog` in AdvantageScope. With `captureDs` on, the enable state
   and joystick inputs are in the log, so you can see what the driver pressed.
4. **Check faults.** `Faults/Active` and `Faults/Seen`, plus the console output. During a match the
   dashboard alerts don't update, so the log is the only place to look.
5. **Check power.** `SystemStats/PowerDistribution/Voltage` dipping low, or undervoltage faults
   ("Voltage Too Low, Check For Brownouts") mean a brownout.
6. **Check CAN.** `CANBus/<bus>/Utilization`, `Bus Off Count`, and `Swerve/Odometry Success %`.
7. **Check timing.** `Timing/Robot/Full Loop` spikes and `GC/GCTime` around the moment.
8. **Check what was running.** `Swerve/Current Command`, and for autos `Auto/Current Trajectory`.
9. **Check pose.** `Swerve/Pose` against `Swerve/Accepted Estimates` and `Swerve/Rejected Estimates`
   on the 3D field. See [AprilTags and pose estimation](vision/apriltags.md).
10. **Go to the motors.** Open the `.hoot` for currents, temperatures and device faults.
11. **Reproduce it** in simulation or a unit test, fix it, and keep the test.

| Symptom | Look at first |
|---|---|
| Robot stopped or stuttered | `SystemStats/PowerDistribution/Voltage`, `Timing/Robot/Full Loop`, CAN keys |
| Drove the wrong way on red | AdvantageScope coordinate system, `Auto/Current Trajectory` |
| Pose jumped | `Swerve/Accepted Estimates`, per-camera `Swerve/<camera>/Estimate/...` or `Vision/<limelight>/Estimate/...` |
| A motor did nothing | `Faults/Active`, the `.hoot` for that device |
| Button did nothing | joystick data in the log, `Swerve/Current Command` |
