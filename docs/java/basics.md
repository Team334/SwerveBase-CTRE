# Java basics for FRC

Our robot code is written in Java. This page covers the parts of the language you need to read and
change this repo. The next two pages cover [classes and objects](classes-and-objects.md) and
[lambdas and generics](lambdas-and-generics.md).

!!! note "Version"
    Checked against the repo on the `wpilib-2027` branch: WPILib 2027.0.0-alpha-8, Java 25
    (`sourceCompatibility = JavaVersion.VERSION_25` in `build.gradle`).

## What Java is and how our code runs

Java source files (`.java`) are text. A **compiler** (`javac`) turns them into **bytecode**
(`.class` files). The **JVM** (Java Virtual Machine) runs the bytecode. The same bytecode runs on
your laptop (simulation) and on the SystemCore controller.

We do not call `javac` by hand. **Gradle** is the build tool. It downloads libraries (WPILib, CTRE,
PhotonVision), compiles everything, runs the tests, and deploys to the robot. The settings live in
`build.gradle` and `vendordeps/`.

| Command | What it does |
| --- | --- |
| `./gradlew build` | Compile and run the tests (Windows: `.\gradlew.bat build`) |
| `./gradlew test` | Run only the unit tests |
| `./gradlew spotlessApply` | Reformat the code to the team style |
| `./gradlew deploy` | Build and copy the code to a connected robot |

The **JDK** (Java Development Kit) is the compiler plus the JVM. WPILib installs its own JDK, and the
project uses it, so you do not install Java separately. See [setup](../start/setup.md).

??? tip "Why does the build fail on my mistake instead of at the robot?"
    The compiler checks types and syntax before anything runs. WPILib also adds a check that every
    loop in a robot command yields (see [loops](#loops) below). A red squiggle in VS Code is the
    compiler telling you early.

## Files, classes and packages

Java code lives in **classes**. One public class per file, and the file name matches the class name.
`Main.java` holds the class `Main`.

```java
package frc.robot;

import org.wpilib.framework.RobotBase;

public final class Main {
  private Main() {}

  public static void main(String... args) {
    RobotBase.startRobot(Robot::new);
  }
}
```

Read it line by line:

- `package frc.robot;` says which **package** (folder of related classes) this file belongs to. It
  must match the folder path: `src/main/java/frc/robot/Main.java`.
- `import org.wpilib.framework.RobotBase;` lets us write `RobotBase` instead of the full name.
- `public final class Main` is a class anyone can see (`public`) that nobody can extend (`final`).
- `private Main() {}` is a constructor nobody else can call, so nobody can make a `Main` object.
- `public static void main(String... args)` is where every Java program starts. `RobotBase.startRobot`
  creates our `Robot` and runs it.

The file itself says not to add anything else here. Put your code in `Robot.java` and the other
folders instead.

??? note "Where things live"
    | Folder | Holds |
    | --- | --- |
    | `src/main/java/frc/robot/` | `Robot.java`, `Constants.java`, `Main.java` |
    | `.../robot/mechanisms/` | One class per mechanism (`Swerve.java`) |
    | `.../robot/opmodes/` | The OpModes you pick on the Driver Station |
    | `.../robot/commands/` | Commands such as `Autos.java` |
    | `src/main/java/frc/lib/` | Team helper code |
    | `src/test/java/` | Unit tests |

## Variables and types

A **variable** is a named box that holds a value. Java is **statically typed**: every variable has a
type that never changes.

| Type | Holds | Example |
| --- | --- | --- |
| `int` | Whole number | `int driverController = 0;` |
| `double` | Decimal number | `double singleTagStdDevsScaler = 5;` |
| `boolean` | `true` or `false` | `boolean isRed = true;` |
| `String` | Text (capital S, it is a class) | `String frontCamName = "front-cam";` |

`int`, `double` and `boolean` are **primitive types**. They are plain values. `String` is an
**object**.

Dividing two `int`s gives an `int`: `7 / 2` is `3`, not `3.5`. Write `7 / 2.0` or `7.0 / 2` to get a
decimal. This bites people in gear-ratio math.

### final and static

- `final` means the variable cannot be reassigned after it is set.
- `static` means it belongs to the class, not to one object. You use it as `Constants.Ports.pdhId`
  without making an object.

A constant is `static final`. This is straight from `Constants.java`:

```java
public static class Ports {
  public static final int driverController = 0;
  public static final int pdhId = 1; // REV PDH default CAN ID (CTRE PDP is 0)
}
```

### Units

Raw `double`s do not say if they are meters or feet. In this repo we use WPILib's unit types or put
the unit in the name:

```java
public static final Time robotPeriod = Seconds.of(0.02);
public static final LinearVelocity compTranslationalVelocity = MetersPerSecond.of(4);
```

!!! example "Try it"
    Open `Constants.java` and find three `double` constants and one `int` constant. For each, say what
    it is and what unit it has. Which ones use a unit type like `LinearVelocity`?

## Naming conventions in this repo

| Thing | Style | Example |
| --- | --- | --- |
| Class, interface, enum, record | `PascalCase` | `VisionPoseEstimator` |
| Method, local variable | `camelCase` | `getHeadingAtTime`, `isRed` |
| Private field | `_camelCase` (leading underscore) | `_driverController`, `_faults` |
| Constant | `camelCase`, in a `Constants` inner class | `robotPeriod`, `ambiguityThreshold` |
| Package | lowercase | `frc.robot.mechanisms` |

Many Java projects write constants as `UPPER_SNAKE_CASE`. **This repo does not.** `Constants.java`
uses plain `camelCase` for constants, and the folder and class names tell you what they are. Follow
the file you are editing. Enum values such as `FaultType.WARNING` and `SysId.Test.FORWARD_DYNAMIC`
are `UPPER_SNAKE_CASE`.

Names must say what the thing is. `frontLeftDriveConfigurator` is good. `x2` is not.

## Operators

| Kind | Operators | Notes |
| --- | --- | --- |
| Math | `+ - * / %` | `%` is the remainder: `7 % 3` is `1` |
| Assign | `= += -= *= /=` | `x += 2;` is `x = x + 2;` |
| Compare | `== != < > <= >=` | Gives a `boolean` |
| Logic | `&& \|\| !` | and, or, not |
| Ternary | `cond ? a : b` | One-line if/else that gives a value |

```java
return running.isEmpty() ? "None" : running.get(0).name();
```

!!! warning "Do not use == on Strings or other objects"
    `==` on objects asks "are these the same object?", not "do they hold the same text?". Use
    `a.equals(b)`. `==` is fine for primitives and enums.

## Making decisions

### if / else

```java
if (loaded.isEmpty() || loaded.get().samples().isEmpty()) {
  // report a fault and return
} else if (isRed) {
  // use the red path
} else {
  // use the blue path
}
```

### switch

`switch` picks one branch by a value. The modern **arrow form** has no fall-through, so you do not
need `break`, and it can give back a value. `FaultsTable` and `FaultLogger` use it on an enum:

```java
switch (f.type()) {
  case INFO -> { /* ... */ }
  case WARNING -> { /* ... */ }
  case ERROR -> { /* ... */ }
}
```

The older colon form (`case INFO:` ... `break;`) still works but you must remember `break`.

## Loops

```java
// for: count a known number of times
for (int i = 0; i < 5; i++) {
  // runs with i = 0, 1, 2, 3, 4
}

// while: repeat until a condition is false
while (!done) {
  // ...
}

// for-each: visit every item in a collection
for (Fault f : faults) {
  // ...
}
```

`CTREUtil.attempt` uses a `for` loop to retry a CAN call up to five times, and `break` to stop early
when it works.

### Loops inside robot commands must yield

The robot code runs one thread. A loop that never gives control back freezes the whole robot, and the
watchdog will complain. In a Commands v3 command, every loop must hand control back each pass with
`co.yield()` (or `co.wait(...)`, `co.waitUntil(...)`, `co.await(...)`). This is from `Swerve.java`:

```java
private void driveLoop(Coroutine co, InputStream velX, InputStream velY, InputStream velOmega) {
  while (true) {
    // ...set the swerve request from the stick values...
    co.yield();   // give control back until the next 20 ms loop
  }
}
```

!!! danger "Never write a loop with no yield in a command"
    `while (!atGoal) { motor.set(0.5); }` with no `co.yield()` will hang the robot. WPILib's build
    plugin checks for this and fails the build. Rules and examples are in
    [Commands v3](../guides/commands-v3.md).

## Methods

A **method** is a named block of code. It has a return type, a name, parameters, and a body.

```java
//  return type   name       parameters
public double scaleInput(double value, double factor) {
  return value * factor;     // return gives the result back
}
```

- `void` means "returns nothing".
- Parameters are the inputs. They are copies: changing a primitive parameter does not change the
  caller's variable.
- **Overloading**: several methods may share a name if their parameters differ.
  `CTREUtil.attempt(action, String)`, `attempt(action, TalonFX)` and `attempt(action, CANcoder)` are
  one idea for three device types.
- Varargs (`String... args`, `AutoCloseable... closeables`) accept any number of values.

Call a method with `object.method(args)`, or `ClassName.method(args)` for `static` ones:

```java
double c = Math.hypot(3, 4);   // 5.0
```

## Arrays

An **array** is a fixed-size list of one type.

```java
Pose2d[] poses = new Pose2d[3];   // three empty slots
poses[0] = Pose2d.ZERO;            // index starts at 0
int count = poses.length;          // 3 (no parentheses)
int[] tags = {1, 2, 3};
```

`Autos.java` builds a `Pose2d[]` to draw a path in the logs. When the size can change, use a
`List` instead ([collections](lambdas-and-generics.md#collections)).

## null and Optional

`null` means "no object here". Calling a method on `null` throws `NullPointerException`, a very
common crash. We avoid `null`. When a value may be missing, the return type says so with
`Optional<T>`:

```java
boolean isRed = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;

if (sample.isEmpty()) break;
var pose = traj.getInitialSample(isRed).orElseThrow().getPose();
```

| Method | Meaning |
| --- | --- |
| `isPresent()` / `isEmpty()` | Is there a value? |
| `get()` | The value, but throws if empty. Check first. |
| `orElse(x)` | The value, or `x` if empty |
| `orElseThrow()` | The value, or throw an exception |

## Comments and Javadoc

```java
// A one-line comment.

/* A block comment. */

/** Javadoc: describes the class or method right below it. */
```

Javadoc comments (`/** ... */`) show up in VS Code when you hover a name, so write them on public
classes and methods. Common tags: `@param`, `@return`, `{@link OtherClass}`. Explain *why*, not what
the next line plainly does. See `Swerve.driveFacing` for a good example.

## Try it

!!! example "Exercise 1: read the constants"
    In `Constants.java`, find where the Limelight list is built (`List.of(...)`). What type is each
    element? What does the `private static final` `determineID` method do in simulation?

!!! example "Exercise 2: a method"
    Write `public static double metersToInches(double meters)` and call it from a scratch class.
    Check `1.0` gives about `39.37`. Then use WPILib's `Units` or the `Meters`/`Inches` unit types
    instead. Which is safer against mixing up units?

!!! example "Exercise 3: spot the bug"
    ```java
    int gearRatio = 150 / 7;
    ```
    Why is this wrong for a gear ratio of about 21.43? Fix it.

??? note "Answers"
    1. Each is a `LimelightCameraConstants` (a record). In simulation `determineID` returns `20 + id`.
    2. The unit types are safer: the compiler rejects adding meters to seconds.
    3. Integer division gives `21`. Use `150.0 / 7`.

Next: [Classes and objects](classes-and-objects.md).
