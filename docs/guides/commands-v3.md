# Commands v3

WPILib 2027 adds Commands v3 (`org.wpilib.command3`, Java only). Commands are written as normal
top-to-bottom code (**coroutines**) instead of `initialize` / `execute` / `isFinished` / `end`
methods. Official docs: [Commands v3](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/index.html),
[Migrating from v2](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/migration-guide.html).

## Mechanisms (was Subsystem)

`Mechanism` is an **interface**. A class that owns hardware implements it:

```java
public class Intake extends AdvancedMechanism { ... }   // our base: faults + self-check
public class Intake implements Mechanism { ... }         // plain v3
```

- `AdvancedMechanism` (in `frc.lib.mechanism`) adds `addFault`, `hasError`, `selfCheck()` and
  `fullSelfCheck()`.
- `Swerve` already extends CTRE's drivetrain, so it `implements SelfChecked` (which extends
  `Mechanism`) instead.
- There is no `new Mechanism(...)`, and no automatic `periodic()`: call it from
  `robotPeriodic()` (see [Robot loop](robot-loop-and-opmodes.md#the-loop-where-periodic-code-goes)).
- Keep hardware private inside the mechanism; expose commands and read-only state.

Only one command can use a mechanism at a time. Scheduling a second one that requires it interrupts
the first, unless the first has a higher priority (`withPriority(int)`, default 0).

## Writing a command

Build commands from the mechanism with `run(co -> { ... })` and always give them a name:

```java
public Command drive(InputStream velX, InputStream velY, InputStream velOmega) {
  return run(co -> {
        isOpenLoop = true;
        while (true) {
          setControl(_fieldCentricRequest.withVelocityX(velX.get()) /* ... */);
          co.yield();   // give control back until the next loop
        }
      })
      .named("Drive");
}
```

The command ends when the code inside returns. Inside, `co` (the `Coroutine`) controls time:

| Call | Does |
|---|---|
| `co.yield()` | pause until the next loop |
| `co.wait(Seconds.of(1))` | pause for a time |
| `co.waitUntil(() -> atGoal())` | pause until a condition is true |
| `co.await(otherCommand)` | run another command and wait for it to finish |
| `co.awaitAll(a, b)` / `co.awaitAny(a, b)` | run several, wait for all / the first |
| `co.fork(cmd)` | start a command in the background and keep going |
| `co.park()` | wait forever (until canceled) |

**Every loop must yield** (`co.yield()`, `co.wait`, `co.waitUntil`, `co.await...` or `co.park()`).
A loop without one freezes the robot. WPILib's compiler plugin checks some of this at build time.

### Sequences and cleanup

Run steps in order by awaiting them; clean up in `whenExited`, which also runs if the command is
canceled or the robot disables:

```java
public Command toggleFieldOriented() {
  return run(co -> {
        co.await(brake().withTimeout(Seconds.of(0.5)));
        isFieldOriented = !isFieldOriented;
      })
      .named("Toggle Field Oriented");
}

// Autos.followTrajectory (trimmed): stop the drive however the path ends
return _swerve
    .run(co -> {
      while (elapsed < traj.getTotalTime()) {
        _swerve.followTrajectory(/* sample at elapsed */);
        co.yield();
      }
    })
    .whenExited(() -> _swerve.setControl(_idle))
    .named("Follow " + name);
```

Other builders: `until(condition)`, `whenCanceled(...)`, `withTimeout(time)`, `withPriority(n)`, and
`Command.noRequirements(...)` for commands that don't need a mechanism.

Built-in groups (`Command.sequence`, `parallel`, `race`) take ownership of **every** mechanism their
children use for the whole group, even children that aren't running yet. If that blocks something,
write the group as one coroutine with `co.await` instead.

### Stopping on a condition

`until(cond)` races the command against a condition check, and the command can still run one more
step in the loop where the condition turns true (children run before their parent each loop). If a
step must not run once something happens (like `fullSelfCheck` stopping the moment an error
appears), fork the work and wait on the condition in the parent:

```java
var check = co.fork(selfCheck()).getForkedCommands().get(0).command();
co.waitUntil(() -> hasError() || !Scheduler.getDefault().isRunning(check));
```

## Triggers and default commands

```java
_driverController.x().whileTrue(_swerve.brake());
_driverController.a().onTrue(_swerve.toggleFieldOriented());
_swerve.setDefaultCommand(_swerve.drive(x, y, omega));
```

Where you create these decides when they are active (global, per OpMode, or per command). See
[Bindings and default commands](robot-loop-and-opmodes.md#bindings-and-default-commands).

## v2 to v3 cheat sheet

| v2 | v3 |
|---|---|
| `extends SubsystemBase` | `implements Mechanism` / `extends AdvancedMechanism` |
| `Subsystem.periodic()` (automatic) | call `mechanism.periodic()` from `robotPeriodic()` |
| `CommandScheduler.getInstance()` | `Scheduler.getDefault()` |
| `runOnce(() -> x())` | `run(co -> x())` or `Command.noRequirements(co -> x())` |
| `run(() -> x())` (forever) | `runRepeatedly(() -> x())` or a `while (true) { ...; co.yield(); }` loop |
| `.withName("A")` | `.named("A")` (required) |
| `a.andThen(b)` / `sequence(a, b)` | `co.await(a); co.await(b);` |
| `parallel(a, b)` | `co.awaitAll(a, b)` |
| `.finallyDo(...)` / `end()` | `.whenExited(...)` |
| `.ignoringDisable(true)` | `Command.noRequirements(...)` (or `controllableDuringDisabled()`) |
| `SysIdRoutine.Direction.kForward` | `SysIdRoutine.Direction.FORWARD` |
| `CommandXboxController.povUp()` | `.dpadUp()` |
| `RobotModeTriggers.autonomous()` | OpModes (or `RobotModeTriggers.autonomous()` still exists) |

## Testing commands

`frc.lib.util.UnitTestingUtil` drives the scheduler in unit tests:

```java
setupTests();                       // HAL, enabled Driver Station, NT
UnitTestingUtil.run(command);       // schedule + one scheduler loop
fastForward(10);                    // 10 more loops (scheduler only, no mechanism periodic)
runToCompletion(command);
reset(mechanism);                   // cancel everything, close hardware
```

`fastForward` does not call mechanism `periodic()`; call it yourself in the test if you need it.
