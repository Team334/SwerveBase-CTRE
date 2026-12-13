# What changed in WPILib 2027

This page is for students who wrote robot code in 2026 or earlier. It lists the changes you will
trip over, with real before-and-after code: "2026" lines come from the 2026 version of this swerve
base (GradleRIO `2026.2.1`), "2027" lines from this repo. A cheat sheet is at the bottom.

!!! warning "Alpha software"
    Checked against the WPILib `2027.0.0-alpha-8` jars (with `javap`), their javadoc, and the
    [WPILib 2027 changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
    in December 2026. Names are still moving between alphas. When something here doesn't compile,
    check the changelog first.

## Bringing 2026 code forward

WPILib says 2026 projects must be **imported** into 2027 (WPILib VS Code has an importer). The
importer tries to rewrite package names, but it can't redesign your robot class or commands, so
expect to fix code by hand. The rest of this page is what you'll fix.

## Packages moved to `org.wpilib`

Every Java package moved from `edu.wpi.first.*` to `org.wpilib.*`, and many classes moved into new
subpackages. You can't just find-and-replace the prefix. Real pairs from this codebase:

| 2026 import | 2027 import |
|---|---|
| `edu.wpi.first.wpilibj.TimedRobot` | `org.wpilib.framework.OpModeRobot` (see below) |
| `edu.wpi.first.wpilibj.RobotBase` | `org.wpilib.framework.RobotBase` |
| `edu.wpi.first.wpilibj.Timer` | `org.wpilib.system.Timer` |
| `edu.wpi.first.wpilibj.DataLogManager` | `org.wpilib.system.DataLogManager` |
| `edu.wpi.first.wpilibj.RobotController` | `org.wpilib.system.RobotController` |
| `edu.wpi.first.wpilibj.Notifier` | `org.wpilib.system.Notifier` |
| `edu.wpi.first.wpilibj.PowerDistribution` | `org.wpilib.hardware.power.PowerDistribution` |
| `edu.wpi.first.hal.HAL` | `org.wpilib.hardware.hal.HAL` |
| `edu.wpi.first.wpilibj.DriverStation` | `org.wpilib.driverstation.MatchState` / `RobotState` |
| `edu.wpi.first.wpilibj.DriverStation.Alliance` | `org.wpilib.driverstation.Alliance` |
| `edu.wpi.first.math.geometry.Rotation2d` | `org.wpilib.math.geometry.Rotation2d` |
| `edu.wpi.first.math.MathUtil` | `org.wpilib.math.util.MathUtil` |
| `edu.wpi.first.math.Matrix` | `org.wpilib.math.linalg.Matrix` |
| `edu.wpi.first.math.system.plant.DCMotor` | `org.wpilib.math.system.DCMotor` |
| `edu.wpi.first.math.kinematics.ChassisSpeeds` | `org.wpilib.math.kinematics.ChassisVelocities` |
| `edu.wpi.first.units.measure.LinearVelocity` | `org.wpilib.units.measure.LinearVelocity` |
| `edu.wpi.first.networktables.NetworkTableInstance` | `org.wpilib.networktables.NetworkTableInstance` |
| `edu.wpi.first.epilogue.Logged` | `org.wpilib.epilogue.Logged` |
| `edu.wpi.first.apriltag.AprilTagFieldLayout` | `org.wpilib.fields.Field` |
| `edu.wpi.first.wpilibj2.command.button.CommandXboxController` | `org.wpilib.command3.button.CommandXboxController` |
| `edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine` | `org.wpilib.command3.sysid.SysIdRoutine` |

!!! tip "Let VS Code find the new package"
    Delete the broken import, put your cursor on the red class name and press `Ctrl+.` (Quick
    Fix). VS Code offers the right `org.wpilib` import. If it offers nothing, the class was renamed or
    removed; search the changelog.

**Constants are now `ALL_CAPS`** (changelog, Alpha 7). For example `Rotation2d.kZero` became
`Rotation2d.ZERO`, `Pose2d.kZero` became `Pose2d.ZERO`, and `Alliance.Red` became `Alliance.RED`.
The rename isn't complete in alpha-8: `Rotation2d.k180deg` still exists next to `Rotation2d.PI`, and
`Swerve.operatorForward` uses it.

## The robot class: `OpModeRobot` and OpModes

In 2026 `Robot` extended `TimedRobot`, and you put code in `autonomousInit()`, `teleopPeriodic()`,
`testInit()` and so on. In 2027 this repo's `Robot` extends `OpModeRobot`:

```java
@Logged(strategy = Strategy.OPT_IN)
public class Robot extends OpModeRobot {
```

Each thing the robot can do is an **OpMode**: a small class the driver picks in the Driver Station.
`OpModeRobot` finds classes marked `@Teleop`, `@Autonomous` or `@Utility` (package
`org.wpilib.opmode`) in `frc.robot` and its subpackages and registers them. From
`frc/robot/opmodes/TeleopOpModes.java`:

```java
@Teleop(name = "Comp Drive")
public static class CompDrive extends PeriodicOpMode {
  private final Robot _robot;

  public CompDrive(Robot r) {
    _robot = r;
  }

  @Override
  public void start() {
    _robot
        .swerve()
        .setDriverVelocities(
            SwerveConstants.compTranslationalVelocity, SwerveConstants.compAngularVelocity);
  }
}
```

Other changes to the robot class:

- `robotInit()` is gone. Put startup code in the `Robot` constructor.
- "Test" mode is now **Utility** mode (`@Utility`, `RobotState.isUtility()`).
- `TimedRobot` still exists (`org.wpilib.framework.TimedRobot`), but this repo doesn't use it.

[Robot loop and OpModes](../guides/robot-loop-and-opmodes.md) explains the OpMode lifecycle and
this repo's OpModes.

## Commands v3

The 2026 base used Commands v2 (`edu.wpi.first.wpilibj2.command`): `SubsystemBase`,
`runOnce(...)`, `SequentialCommandGroup`. This repo uses **Commands v3** (`org.wpilib.command3`),
where a command is a coroutine: normal top-to-bottom code that yields once per loop.

- Commands are now vendordeps. This repo has `vendordeps/CommandsV3.json`. Commands v2 still exists
  as `org.wpilib.command2`, but `CommandsV3.json` declares a conflict with it, with the message
  "Users can not have both Commands v2 and Commands v3 vendordeps in their robot program."
- `Subsystem` became `Mechanism`, an interface, and there's no automatic `periodic()`.
- Commands run from `Scheduler.getDefault().run()` in `Robot.robotPeriodic()`.

Don't mix the two styles. [Commands v3](../guides/commands-v3.md) teaches v3 from scratch.

## Units

The units library moved to `org.wpilib.units` and otherwise works the way it did in 2026:

```java
import static org.wpilib.units.Units.*;

public static final Time robotPeriod = Seconds.of(0.02);
// ...
super(Constants.robotPeriod.in(Seconds));
```

There are two classes named `Units`. `org.wpilib.units.Units` holds the unit objects (`Seconds`,
`MetersPerSecond`). `org.wpilib.math.util.Units` holds the plain conversion helpers like
`Units.inchesToMeters(12)`. `Constants.java` imports both: the first with `import static`, the
second by name.

## Speeds became velocities

WPILib renamed "speeds" to "velocities" in kinematics (changelog, Alpha 5 and Alpha 8):

| 2026 | 2027 |
|---|---|
| `ChassisSpeeds` | `ChassisVelocities` |
| `speeds.vxMetersPerSecond`, `.omegaRadiansPerSecond` | `speeds.vx`, `.omega` (still meters and radians per second) |
| `ChassisSpeeds.fromRobotRelativeSpeeds(speeds, heading)` | `speeds.toFieldRelative(heading)` |
| `kinematics.toChassisSpeeds(states)` | `kinematics.toChassisVelocities(velocities)` |
| `SwerveModuleState` | `SwerveModuleVelocity` (fields `velocity` and `angle`) |

`toFieldRelative` returns a new object and leaves the original alone; WPILib made the kinematics
functions immutable in Alpha 5. From `Swerve.java`:

```java
// 2026
ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getHeading())
// 2027
getChassisVelocities().toFieldRelative(getHeading())
```

Vendors follow at their own pace. CTRE's request method changed from `withSpeeds(...)` to
`withVelocity(...)`, but ChoreoLib's `sample.getChassisSpeeds()` kept its old name and now returns a
`ChassisVelocities`.

## `Rotation2d` angles now wrap

A `Rotation2d` now stores only the cosine and sine of the angle (its javadoc: "a point on the unit
circle"). So it can't remember whole turns. `getDegrees()` returns a value in [-180, 180] and
`getRadians()` one in [-π, π]:

```java
Rotation2d.fromDegrees(270).getDegrees();  // -90.0 in 2027 (270.0 in 2026)
```

The changelog marks this as a **silent breaking change** for `getRadians()`, `getDegrees()` and
`getRotations()`: your code still compiles, it just gets different numbers. That breaks anything that
counts turns, like "how far has the robot spun since boot" or a turret with a cable limit.

If you need the total angle, keep it in a `double` (or an `Angle` measure, as WPILib suggests) and
add up the small change each loop. `Swerve.logOnboardImu()` does this for the SystemCore IMU's yaw:

```java
_onboardYawTotal += MathUtil.angleModulus(yaw - _lastOnboardYaw);
_lastOnboardYaw = yaw;
```

`angleModulus` wraps each one-loop change into [-π, π], and the running total never wraps. The same
works with a `Rotation2d` reading (`current.getRadians()` in place of `yaw`), as long as the robot
turns less than half a turn per loop. See [SystemCore](overview.md) for the full method.

## `DriverStation` split into `MatchState` and `RobotState`

The big `DriverStation` class was split up (changelog, Alpha 5). What this repo imports:

| 2026 | 2027 | Used in |
|---|---|---|
| `DriverStation.getAlliance()` | `MatchState.getAlliance()` | `Swerve.periodic()`, `Autos` |
| `DriverStation.isDisabled()` | `RobotState.isDisabled()` | `Swerve.periodic()` |
| `DriverStation.isFMSAttached()` | `RobotState.isFMSAttached()` | `Robot.robotPeriodic()`, `FaultLogger` |
| `DriverStation.reportError(...)` | `DriverStationErrors.reportError(...)` | `FaultLogger` |
| `DriverStation.silenceJoystickConnectionWarning(b)` | `DriverStationBackend.silenceJoystickConnectionAlert(b)` | `Robot`, `UnitTestingUtil` |

`MatchState` holds match data (alliance, match time, match number, game data). `RobotState` holds
robot state (enabled, mode, current OpMode, DS and FMS attached). `DriverStationBackend` lives in
`org.wpilib.driverstation.internal`: "internal" means WPILib may change it without warning, so this
repo only uses it for the one call above. `DriverStation` itself still exists, but in alpha-8 it
only hands out gamepads (`getGamepad`, `getGenericHID`) and starts DS logging.

## Fields and the field origin

AprilTag field layouts became part of a general `Field` class (`org.wpilib.fields`), and the
AprilTag library itself moved to a vendordep (`vendordeps/AprilTag.json`):

```java
// 2026
AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
// 2027 (Constants.FieldConstants)
public static final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
```

`field.getTagPose(id)` still returns an `Optional<Pose3d>`. Poses come out relative to the field's
**origin**, which you set with `setOrigin(...)`. WPILib's built-in choices are
`Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE` and `RED_ALLIANCE_WALL_RIGHT_SIDE`.

This repo picks its own origin instead: the **Center/Red** frame, with (0, 0) at the center of the
field and +X pointing away from the red alliance wall. `FieldConstants.centerOrigin` sets it:

```java
f.setOrigin(
    new Pose3d(
        f.getFieldLength() / 2, f.getFieldWidth() / 2, 0, new Rotation3d(0, 0, Math.PI)));
```

Some data still uses the old blue-wall frame. Limelight poses are converted in `LimelightCamera`
using the field's origin. Choreo paths (ChoreoLib `2027.0.0-alpha-3`) are not converted: autos
won't line up until Choreo saves center-origin paths. [This codebase](../guides/overview.md)
explains the frame and the AdvantageScope setting that matches it.

## Telemetry and Tunables replaced SmartDashboard

In Alpha 7, WPILib replaced `SmartDashboard`, `SendableChooser` and `Sendable` with two new APIs:

- **Telemetry** (`org.wpilib.telemetry`) sends values out: `Telemetry.log("path", value)`.
  `TelemetryRegistry.registerBackend(path, backend)` decides where a path goes (NetworkTables, a
  log file, or both). `Robot.robotPeriodic()` uses it to send DogLog's values only to the log file
  once the FMS is attached.
- **Tunables** (`org.wpilib.tunable`) bring values in, so you can change a number while the robot
  runs: `Tunables.addDouble("name", default)` returns a `TunableDouble` with `get()`. The chooser
  is now `Selectable`.

This repo mostly goes through DogLog, which sits on top of both:

```java
// frc/robot/utils/LimelightCamera.java
_hdr = DogLog.tunable("Vision/" + name + "/HDR", false);   // a TunableBoolean
```

Create a tunable **once**, as a field. Don't create one inside a command factory or an OpMode
constructor, which can run many times.

The 2026 base put buttons on SmartDashboard (`SmartDashboard.putData("Reset Heading", ...)`). In
2027 those actions are driver bindings or Utility OpModes, like **Reset Pose**.

**Epilogue** still logs fields marked `@Logged`, but `Epilogue.bind(...)` now only accepts a
`TimedRobot`. So `Robot` updates it by hand every loop:

```java
// Epilogue.bind only accepts a TimedRobot
addPeriodic(() -> Epilogue.update(this), getPeriod());
```

`Alert` moved to `org.wpilib.util.Alert`. See [Logging and debugging](../logging-and-debugging.md)
for how all of this shows up in AdvantageScope.

## Time: monotonic, and nanoseconds

The roboRIO's "FPGA time" is gone. WPILib renamed it the **monotonic** clock (a clock that only
moves forward):

| 2026 | 2027 |
|---|---|
| `Timer.getFPGATimestamp()` (seconds) | `Timer.getMonotonicTimestamp()` (seconds) |
| `RobotController.getFPGATime()` (microseconds) | `RobotController.getMonotonicTime()` (**nanoseconds**) |

`Timer.getTimestamp()` also exists. It returns monotonic time by default, but its time base can be
replaced, so use `getMonotonicTimestamp()` when you need a steady clock. The changelog marks the
switch to nanoseconds as **silent breaking**: `RobotController.getTime()` and `getMonotonicTime()`
return 1000 times bigger numbers than the old microsecond values. Data logs and NetworkTables still
use microseconds in their files and network messages.

In this repo, `LimelightCamera` and `VisionPoseEstimator` timestamp with `getMonotonicTimestamp()`,
and `Autos` measures elapsed time with `getTimestamp()`. Phoenix 6 `26.70` dropped CTRE's
`Utils.fpgaToCurrentTime`, so `Swerve.fpgaToCurrentTime` re-creates it on top of
`getMonotonicTimestamp()`. Its comment says the clock epochs still need checking on SystemCore
hardware.

## Other changes you might hit

- **Java 25** instead of Java 17. Newer Java features work, and WPILib's compiler plugin adds
  checks, including one for integer division where you meant a decimal (Alpha 7).
- **Hardware**: CAN devices take a `CANPort` (like `CANPort.CAN_S0`), and some roboRIO-only classes
  are gone. See [SystemCore](overview.md).
- **Motor controllers**: `MotorController.set()` was renamed `setThrottle()`. This repo uses CTRE
  motors, so it doesn't use that class.
- **Gamepads**: Alpha 5 replaced the per-controller classes with one `Gamepad` class, and Alpha 7
  brought them back. `CommandXboxController` is in `org.wpilib.command3.button`.
- **Removed tools**: Shuffleboard, the SmartDashboard app, PathWeaver and RobotBuilder. Use
  AdvantageScope or Elastic for dashboards, and a path tool like Choreo (what this repo uses).
- **Vendordeps**: AprilTag, CameraServer and both command libraries are vendordeps now. See
  [Vendordeps](../vendordeps.md).

## Cheat sheet: 2026 to 2027

| 2026 | 2027 |
|---|---|
| `edu.wpi.first.*` | `org.wpilib.*` (new subpackages, see the table above) |
| `class Robot extends TimedRobot` | `class Robot extends OpModeRobot` plus OpMode classes |
| `robotInit()` | `Robot` constructor |
| `autonomousInit()`, `teleopPeriodic()` | `@Autonomous` / `@Teleop` OpModes with `start()`, `periodic()`, `end()` |
| Test mode, `testInit()` | Utility mode, `@Utility` OpModes |
| `SubsystemBase`, `CommandScheduler` | `Mechanism`, `Scheduler.getDefault()` (Commands v3) |
| `runOnce(...)`, `SequentialCommandGroup` | `run(co -> { ... }).named("...")`, `co.await(...)` |
| `ChassisSpeeds` | `ChassisVelocities` |
| `vxMetersPerSecond`, `omegaRadiansPerSecond` | `vx`, `omega` |
| `ChassisSpeeds.fromRobotRelativeSpeeds(s, h)` | `s.toFieldRelative(h)` |
| `SwerveModuleState` | `SwerveModuleVelocity` |
| `Rotation2d.kZero`, `Pose2d.kZero` | `Rotation2d.ZERO`, `Pose2d.ZERO` |
| `Rotation2d.getDegrees()` keeps 270 | returns -90 (wraps to [-180, 180]) |
| `DriverStation.getAlliance()` | `MatchState.getAlliance()` |
| `DriverStation.isEnabled()`, `isFMSAttached()` | `RobotState.isEnabled()`, `isFMSAttached()` |
| `Alliance.Red`, `Alliance.Blue` | `Alliance.RED`, `Alliance.BLUE` |
| `AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded)` | `Field.loadField(Fields.FRC_2026_REBUILT_WELDED)` |
| Blue-wall field origin | Any origin via `Field.setOrigin(...)`; this repo uses Center/Red |
| `SmartDashboard.putNumber(...)` | `Telemetry.log(...)` or `DogLog.log(...)` |
| `SendableChooser` | `Selectable` (or an OpMode per choice) |
| `SmartDashboard.getNumber(...)` for live tuning | `Tunables.addDouble(...)` or `DogLog.tunable(...)` |
| `Epilogue.bind(this)` | `addPeriodic(() -> Epilogue.update(this), getPeriod())` |
| `Timer.getFPGATimestamp()` | `Timer.getMonotonicTimestamp()` |
| `RobotController.getFPGATime()` (µs) | `RobotController.getMonotonicTime()` (ns) |
| `new PowerDistribution()` | `new PowerDistribution(CANPort.CAN_S0, 1, ModuleType.REV)` |
| `edu.wpi.first.wpilibj.Alert` | `org.wpilib.util.Alert` |
| Java 17 | Java 25 |
