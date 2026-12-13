# Robot loop and OpModes

In 2027 the robot class is an `OpModeRobot` instead of a `TimedRobot`. Instead of fixed
`autonomousInit()` / `teleopPeriodic()` methods, you register **OpModes** and the driver picks one in
the Driver Station.

## OpModes

An OpMode is a class annotated with `@Teleop`, `@Autonomous` or `@Utility` (package
`org.wpilib.opmode`). `OpModeRobot` finds every annotated class in `frc.robot` and its subpackages
automatically. A class must be `public`, not abstract, and have a public constructor that takes
nothing or takes the `Robot`.

This project's OpModes (`frc.robot.opmodes`):

| Mode | Name | Runs |
|---|---|---|
| Teleop | Comp Drive | full driver speeds (`SwerveConstants.comp*Velocity`); bindings and the default drive command do the rest |
| Teleop | Testing Drive | the same, at the safer `SwerveConstants.testing*Velocity` caps for the pit and practice |
| Autonomous | Example | `Autos.example()` (a Choreo path) |
| Autonomous | trenchNeutralBump | `Autos.trenchNeutralBump()` (a Choreo path) |
| Utility | Self Check | `Swerve.fullSelfCheck()` |
| Utility | Clear Faults | `FaultLogger.clear()` |
| Utility | Reset Pose | resets odometry to the blue corner, facing red |
| Utility | Wheel Radius Characterization | see [Tuning swerve](../tuning/swerve.md) |
| Utility | Calculate Chassis MOI | see [Tuning swerve](../tuning/swerve.md) |
| Utility | Calculate Motor Max Speed/Torque | prints max speed and torque as an info alert |
| Utility | Steer / Rotation + Forward/Reverse Quasistatic/Dynamic | one swerve SysId test each, group **Swerve SysId** (`SysIdOpModes`; Translation is commented out, see [Tuning swerve](../tuning/swerve.md)) |

Each teleop sets its speed caps in `start()` (on Enable), not in its constructor (which runs when
it's picked on the DS). Until a teleop starts, the caps are the Testing ones.

OpMode names must be 32 characters or fewer.

### Lifecycle

From the `OpModeRobot` javadoc:

1. The OpMode is **constructed when it is selected** in the Driver Station (and again after every
   enable → disable cycle). So never create hardware or tunables inside an OpMode; keep those in
   `Robot` and pass the `Robot` in.
2. While selected and disabled, `disabledPeriodic()` runs.
3. On enable, `start()` runs once, then `periodic()` every loop.
4. On disable or switching OpMode, `end()` runs, then the OpMode is closed and thrown away.
5. With no OpMode selected, `Robot.nonePeriodic()` runs.

### `CommandOpMode`

Most OpModes here just run one command. `CommandOpMode` schedules it in `start()` and cancels it in
`end()`:

```java
@Autonomous(name = "Example")
public static class Example extends CommandOpMode {
  public Example(Robot r) {
    super(r.autos().example());
  }
}
```

Adding an auto or utility = add one of these (see [Autos with Choreo](autos-choreo.md)).

## The loop: where periodic code goes

`Robot.robotPeriodic()` runs every loop (20 ms), enabled or not, with or without an OpMode:

```java
public void robotPeriodic() {
  _swerve.periodic();             // mechanism periodic, called by hand
  Scheduler.getDefault().run();   // runs triggers and commands
  // FMS logging switch, GC stats, loop timing
}
```

**Commands v3 has no `Subsystem.periodic()`.** The WPILib migration guide says to call the
mechanism's periodic method yourself, usually from `robotPeriodic()`. So when you add a mechanism with
a `periodic()` (logging, state updates), add `_mechanism.periodic();` next to `_swerve.periodic()`.
Same for `simulationPeriodic()`.

Things that run on their own schedule use `addPeriodic(runnable, seconds)` in the `Robot`
constructor, for example `FaultLogger::update` once a second and Epilogue every loop.

## Bindings and default commands

Bindings (`controller.a().onTrue(...)`) and default commands (`mechanism.setDefaultCommand(...)`)
belong to the **scope** where they were created:

- created in the **`Robot` constructor** → **global**: active in every OpMode while enabled (how the
  driver bindings work now)
- created inside an **OpMode constructor** → active only while that OpMode is selected
- created inside a **command** → active only while that command runs

So "teleop-only" bindings can go in the teleop OpMode's constructor, or use
`RobotModeTriggers.teleop().and(button)`.

## Enabled vs disabled

- Commands that require a mechanism are canceled when the robot disables and won't start while
  disabled (unless the mechanism overrides `controllableDuringDisabled()`).
- Commands with no requirements (`Command.noRequirements(...)`) keep running while disabled, so
  one that holds a setting should end itself on disable (`co.waitUntil(RobotState::isDisabled)`).

## Field-centric driving

- Driving is field-centric by default (`Swerve.isFieldOriented = true`); **A** toggles robot-centric.
- "Forward" on the stick is away from **your own** alliance wall. While disabled, `Swerve.periodic()`
  sets CTRE's operator-forward direction from the Driver Station alliance
  (`FieldFrame.operatorForward(alliance)`), so it is right on both red and blue.
- **Y** resets the heading to face away from your alliance wall.

## Driver bindings

| Button | Action |
|---|---|
| Left stick | translate |
| Right stick X | rotate |
| X (hold) | brake (wheels in an X) |
| A | toggle field-centric |
| Y | reset heading |
