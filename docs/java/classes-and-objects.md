# Classes and objects

Java is object oriented. A **class** is a blueprint. An **object** (also called an **instance**) is
one thing built from that blueprint. This page uses classes from this repo as examples. It assumes
you read [Java basics](basics.md).

## Classes, objects, fields, constructors

```java
public class FaultsTable implements AutoCloseable {
  private final String group;                                  // a field
  private final Map<Fault, Alert> alerts = new HashMap<>();    // a field with a starting value

  public FaultsTable(String group) {                           // a constructor
    this.group = group;
  }
}
```

- A **field** is a variable that belongs to an object. Each `FaultsTable` has its own `group`.
- A **constructor** has the class's name and no return type. It runs once when you write
  `new FaultsTable("Swerve")` and sets the object up.
- `new` creates the object. The result is stored in a variable: `var table = new FaultsTable("Swerve");`
- `this` means "this object". `this.group = group;` stores the parameter `group` into the field
  `group`. Without `this`, both names mean the parameter.
- A method called on an object (`table.set(faults)`) can read and change that object's fields.

In `CommandOpMode` the constructor takes the command to run and keeps it:

```java
public abstract class CommandOpMode extends PeriodicOpMode {
  private final Command _command;

  protected CommandOpMode(Command command) {
    _command = command;
  }
}
```

Here the repo's field style shows: private fields start with `_`, so you can tell fields from
parameters. Where we do not use the underscore (`group` above), `this.` is how you tell them apart.

## Access modifiers

| Modifier | Who can use it |
| --- | --- |
| `public` | Anyone |
| `protected` | The same package and subclasses |
| (none) | The same package only |
| `private` | Only this class |

Make fields `private` and expose only what others need through methods. That lets you change the
inside later without breaking callers. In the repo, hardware objects stay `private` inside
`mechanisms/` so commands cannot reach into them (see `AGENTS.md`).

## static vs instance

- An **instance** field or method belongs to one object and needs `new` first.
- A **static** field or method belongs to the class itself.

```java
FaultLogger.report("text", FaultType.INFO);   // static: called on the class
swerve.resetPose(pose);                        // instance: called on an object
```

`FaultLogger` is built entirely from `static` members. Its lists (`faultReporters`, `activeFaults`)
are shared by the whole program. That is convenient but it is global state, so unit tests must clear
it (`FaultLogger.clear()` in `UnitTestingUtil.reset`).

A `static` method cannot use `this` or instance fields, because there is no object.

## Inheritance: extends

`extends` makes a new class that **is a** more specific version of an existing one. It gets all the
parent's public and protected members.

```java
public class Swerve extends TunerSwerveDrivetrain implements SelfChecked {
```

`Swerve` is a `TunerSwerveDrivetrain` (CTRE's generated swerve drivetrain from
`generated/TunerConstants.java`), so it already knows how to talk to the modules and run odometry.
`Swerve` adds our own commands, vision, and logging on top.

`@Override` marks a method that replaces one from the parent. The compiler errors if no such parent
method exists, which catches typos:

```java
@Override
public void start() {
  Scheduler.getDefault().schedule(_command);
}
```

Use `super(...)` to call the parent's constructor. `CommandOpMode` subclasses do it:

```java
public ClearFaults(Robot r) {
  super(Command.noRequirements(co -> FaultLogger.clear()).named("Clear Faults"));
}
```

A class can extend only **one** class.

!!! tip "Prefer small hierarchies"
    Inheritance ties a child tightly to its parent. We use it where a library asks for it (CTRE's
    drivetrain, WPILib's `PeriodicOpMode`) and otherwise prefer plain objects that hold each other.

## Interfaces: implements

An **interface** is a list of methods a class promises to have. A class can implement many.

```java
public interface SelfChecked extends Mechanism {
  public default Command selfCheck() {
    return run(co -> {}).named(getName() + " Checks");
  }
}
```

A `default` method has a body that implementers get for free and may override. `Swerve` implements
`SelfChecked`, so the pit self-check can treat any such mechanism the same way.

`AutoCloseable` is a JDK interface with one method, `close()`. Classes that hold resources
(`FaultsTable`, `VisionPoseEstimator`, `AdvancedMechanism`) implement it so tests can release them.
`UnitTestingUtil.reset(AutoCloseable... closeables)` calls `close()` on each.

An interface with exactly one abstract method is a **functional interface** and can be written as a
lambda. `InputStream` in `src/main/java/frc/lib/InputStream.java` is one. See
[Lambdas and generics](lambdas-and-generics.md).

## Abstract classes

An **abstract** class is incomplete on purpose. You cannot write `new` on it. It exists to be
extended.

```java
/** An OpMode that runs one command while it's enabled. */
public abstract class CommandOpMode extends PeriodicOpMode {
```

`CommandOpMode` does the shared work (schedule the command in `start()`, cancel it in `end()`).
Each subclass only picks which command. `AdvancedMechanism` is another abstract class: it implements
`SelfChecked` and `AutoCloseable` and holds the fault set that every mechanism needs.

| | Interface | Abstract class |
| --- | --- | --- |
| Can hold fields (state) | No (only constants) | Yes |
| A class may use | Many | One |
| Use for | "can do X" | "is a kind of X, with shared code" |

## Nested and inner static classes

A class may be declared inside another. `static` nested classes do not need an outer object.

`Constants.java` groups values this way:

```java
public final class Constants {
  public static class Ports {
    public static final int driverController = 0;
  }
}
```

You write `Constants.Ports.driverController`, or `import frc.robot.Constants.Ports;`.

`UtilityOpModes` nests one class per OpMode, each with an annotation:

```java
public final class UtilityOpModes {
  private UtilityOpModes() {}   // not meant to be created: it is just a folder of classes

  @Utility(name = "Clear Faults")
  public static class ClearFaults extends CommandOpMode {
    public ClearFaults(Robot r) {
      super(Command.noRequirements(co -> FaultLogger.clear()).named("Clear Faults"));
    }
  }
}
```

`Swerve` also has a `private class WheelRadiusCharacterizationState` that only `Swerve` uses. It
has no `static`, so it's an **inner** class: each one belongs to a `Swerve` object and can use that
object's fields.

## Records

A **record** is a short way to write a class that only carries data. Java makes the constructor,
getters, `equals`, `hashCode` and `toString` for you. Fields are `final`.

```java
public record LimelightCameraConstants(
    String name,
    double cameraStdDevsScaler,
    double singleTagMaxDistance,
    double multiTagMaxDistance) {}
```

Create one with `new LimelightCameraConstants("limelight-front", 1.0, 3.0, 6.0)` (values here are
only an example). Read a field by its name as a method, with no `get`: `c.name()`.

`VisionPoseEstimate` in `VisionPoseEstimator.java` is a record too (`pose`, `timestamp`, `ambiguity`,
and more), and it is why you see `VisionPoseEstimate::pose` in the streams in `Swerve`. A record may
also hold extra methods, like `FaultsTable.Fault`, which overrides `equals` and `toString`.

!!! warning "Records and arrays"
    A record holding an `int[]` (as `VisionPoseEstimate.detectedTags` does) compares the array by
    reference, not by contents. Two estimates with equal tag lists are not `equals` unless you
    override it.

## Enums

An **enum** is a fixed set of named values.

```java
public static enum FaultType {
  INFO,
  WARNING,
  ERROR
}
```

Enums can carry data and methods. `SysId.Test` has a label, a flag and a direction per value:

```java
public enum Test {
  FORWARD_QUASISTATIC("Forward Quasistatic", true, Direction.FORWARD),
  REVERSE_QUASISTATIC("Reverse Quasistatic", true, Direction.REVERSE),
  // ...
}
```

Enums work great in `switch` (see [Java basics](basics.md#switch)) and are compared with `==`.

## Annotations

An **annotation** starts with `@` and adds information for the compiler or a library. It does not
run code itself.

| Annotation | From | What it does here |
| --- | --- | --- |
| `@Override` | Java | Compiler checks you really replace a parent method |
| `@FunctionalInterface` | Java | Compiler checks the interface has one abstract method (`InputStream`) |
| `@Logged` | WPILib Epilogue | Logs this field or method every loop. `@Logged(name = "Is Open Loop")` sets the log name |
| `@Teleop`, `@Autonomous`, `@Utility` | WPILib OpModes | Registers the class as an OpMode with that name and mode |
| `@Test`, `@AfterEach` | JUnit | Marks unit tests and clean-up (`src/test/java/`) |

```java
@Teleop(name = "Comp Drive")
public static class CompDrive extends PeriodicOpMode { /* ... */ }
```

See [Robot loop and OpModes](../guides/robot-loop-and-opmodes.md) for how the Driver Station lists
these. Driver Station OpMode names are capped at 32 characters.

## Exceptions and try/catch

An **exception** is an object thrown when something goes wrong, such as `NullPointerException`.
An uncaught exception ends the current code path (and on a robot, may crash the program). You catch
one with `try`/`catch`:

```java
for (AutoCloseable closeable : closeables) {
  try {
    closeable.close();
  } catch (Exception e) {
    e.printStackTrace();
  }
}
```

This is from `UnitTestingUtil.reset`: closing one resource failing must not stop the rest.

On the robot we prefer not to throw. We **report** faults and keep running, so the robot does not
die mid-match. Two styles in the repo:

1. **Retry and report.** `CTREUtil.attempt` runs a CTRE call (it returns a `StatusCode`, not an
   exception) up to 5 times, then reports success or failure:

    ```java
    for (int i = 0; i < 5; i++) {
      statusCode = action.get();
      if (statusCode.isOK()) break;
    }

    if (statusCode.isOK()) {
      FaultLogger.report(deviceName + " - Action Successful.", FaultType.INFO);
      return false;
    } else {
      FaultLogger.report(
          deviceName + " - Action Failed - " + statusCode.getDescription(), FaultType.ERROR);
      return true;
    }
    ```

2. **Check first, report a fault.** `Autos.followTrajectory` takes an `Optional` trajectory. If it is
   missing or empty, it returns a command that reports an error fault instead of crashing:

    ```java
    if (loaded.isEmpty() || loaded.get().samples().isEmpty()) {
      return Command.noRequirements(
              co -> FaultLogger.report("Missing or empty trajectory " + name, FaultType.ERROR))
          .named("Follow " + name);
    }
    ```

Faults show up as Driver Station alerts and in the logs. See
[Logging and debugging](../logging-and-debugging.md).

`throw` raises an exception yourself. `orElseThrow()` on an `Optional` does it when empty. Use it
for "this can never happen" bugs, not for ordinary hardware problems.

## Try it

!!! example "Exercise 1: add an OpMode"
    Copy `ClearFaults` in `UtilityOpModes.java`. Give it a new `name` and a command that logs a line
    with `DataLogManager.log`. Which class does it extend, and what does the `super(...)` call do?

!!! example "Exercise 2: a record"
    Write a record `Waypoint(String name, double xMeters, double yMeters)`. Create one and print it.
    What does `toString()` show without you writing it?

!!! example "Exercise 3: classify"
    For each, say class, interface, abstract class, record or enum: `SelfChecked`, `CommandOpMode`,
    `FaultType`, `VisionPoseEstimate`, `Swerve`.

??? note "Answers"
    1. `CommandOpMode`. `super(...)` passes the command to its constructor, which stores it.
    2. Something like `Waypoint[name=A, xMeters=1.0, yMeters=2.0]`.
    3. Interface, abstract class, enum, record, class.

Next: [Lambdas and generics](lambdas-and-generics.md).
