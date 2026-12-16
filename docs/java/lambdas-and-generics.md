# Lambdas, generics and collections

These features look odd at first, but robot code is full of them. This page explains the syntax
using real lines from this repo. Read [Java basics](basics.md) and
[Classes and objects](classes-and-objects.md) first.

## Why command code is full of lambdas

A robot does not do things now. It describes things to do later, every 20 ms. When you write
"drive using the joystick", you cannot pass the stick *value* (it is one number, from this moment).
You pass **a way to get the value each time it is needed**. In Java that "way to get" is a piece of
code you pass around. A **lambda** is a short way to write that piece of code.

Commands v3 does the same: `run(co -> { ... })` hands the scheduler a block of code to run later,
on the robot loop.

## Lambdas

A lambda is a nameless method. Syntax: `(parameters) -> body`.

```java
x -> x * 2                    // one parameter, one expression
(a, b) -> a + b               // two parameters
() -> 0                       // no parameters
co -> { doThing(); doMore(); } // a block body, use ; and braces
```

From `InputStream.java`:

```java
public static final InputStream zero = of(() -> 0);

public default InputStream map(DoubleUnaryOperator operator) {
  return () -> operator.applyAsDouble(getAsDouble());
}

public default InputStream pow(double exponent) {
  return map(x -> Math.pow(x, exponent));
}
```

A lambda can only be used where Java expects a **functional interface**: an interface with exactly
one abstract method. The compiler matches the lambda to that method.

## Functional interfaces we use

| Interface | Method | Takes / returns | Where in this repo |
| --- | --- | --- | --- |
| `Runnable` | `run()` | nothing / nothing | `addPeriodic(() -> Epilogue.update(this), ...)` in `Robot.java` |
| `Supplier<T>` | `get()` | nothing / `T` | `Supplier<Rotation2d> heading` in `Swerve.driveFacing`; `Supplier<StatusCode>` in `CTREUtil.attempt` |
| `Consumer<T>` | `accept(T)` | `T` / nothing | Collection `forEach`, e.g. `alerts.values().forEach(...)` |
| `Function<A, B>` | `apply(A)` | `A` / `B` | `Function<Double, Rotation2d> gyroAtTime` in `VisionPoseEstimator.buildFromConstants` |
| `BooleanSupplier` | `getAsBoolean()` | nothing / `boolean` | `FaultLogger.register(BooleanSupplier condition, ...)`, `SysId` stop conditions |
| `DoubleSupplier` | `getAsDouble()` | nothing / `double` | `InputStream` (it extends this) |
| `DoubleUnaryOperator` | `applyAsDouble(double)` | `double` / `double` | `InputStream.map` |

The `Double`-flavored names (`DoubleSupplier`) avoid boxing a `double` into an object, which
creates less garbage in the 20 ms loop.

!!! note "Our own functional interface"
    `InputStream` is marked `@FunctionalInterface`. It extends `DoubleSupplier` and adds `default`
    methods so you can chain: `InputStream.of(controller::getLeftY).deadband(0.02, 1).negate().signedPow(2)`.
    Each call wraps the previous stream in a new lambda. Nothing runs until something calls `get()`.

## Method references

When a lambda only calls one existing method, write `Class::method` or `object::method`.

| Form | Meaning | Repo example |
| --- | --- | --- |
| `object::method` | Call this method on that object | `this::getHeadingAtTime`, `_swerve::getDriverAngularVelocity` |
| `Class::staticMethod` | Call a static method | `FaultLogger::update` |
| `Class::instanceMethod` | Call it on whatever is passed in | `VisionPoseEstimate::pose`, `Alert::close` |
| `Class::new` | Call the constructor | `Robot::new` in `Main.java` |

Each pair below is the same thing:

```java
VisionPoseEstimator.buildFromConstants(VisionConstants.frontCam, this::getHeadingAtTime);
VisionPoseEstimator.buildFromConstants(VisionConstants.frontCam, t -> this.getHeadingAtTime(t));
```

The method must fit the functional interface. `getHeadingAtTime(double timestamp)` returns a
`Rotation2d`, so it fits `Function<Double, Rotation2d>`.

In `Robot.java`:

```java
baseVelX.scale(_swerve::getDriverTranslationalVelocity)
```

`scale` wants a `DoubleSupplier`. We pass the *method*, not its result. If we wrote
`_swerve.getDriverTranslationalVelocity()` we would pass one number that never changes. This is the
most common beginner mistake with lambdas: `::name` without parentheses passes the method;
`name()` calls it now.

## Lambdas in commands

Commands v3 command bodies are lambdas that take a `Coroutine` (the repo names it `co`):

```java
Command.noRequirements(co -> FaultLogger.clear()).named("Clear Faults")
```

```java
return _swerve.run(co -> {
      boolean isRed = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
      // ...drive the trajectory...
    })
    .named("Follow " + name);
```

Everything between the braces runs when the scheduler runs the command, not when you build it. The
`co` parameter is how the body pauses (`co.yield()`, `co.wait(...)`). Rules are in
[Commands v3](../guides/commands-v3.md).

Triggers take commands too, so a button press can start one:

```java
_driverController.x().whileTrue(_swerve.brake());
_driverController.a().onTrue(_swerve.toggleFieldOriented());
```

## Capturing variables

A lambda can use variables from the method around it. This is called **capturing**. The rule: the
captured local variable must be **effectively final**, meaning it is never changed after it is set.

```java
public Command followTrajectory(String name, Optional<Trajectory<SwerveSample>> loaded, ...) {
  var traj = loaded.get();                 // set once
  return _swerve.run(co -> {
    DogLog.log("Auto/Current Trajectory Name", traj.name());   // OK: traj never changes
  }).named("Follow " + name);               // OK: name never changes
}
```

```java
int count = 0;
Runnable r = () -> count++;   // compile error: count changes, so it cannot be captured
```

If you need a changing value, keep it in a **field** (fields may be changed, as `_previousRotationSetpoint`
is in `Swerve.driveFacing`), or inside the lambda as its own local variable.

Remember that a captured object is captured by reference. A lambda that holds a `Pose2d` holds *that*
pose. If you want a fresh value every time, capture a `Supplier<Pose2d>` instead.

## Generics

A **generic** class or method takes a type as a parameter, written in `< >`. It lets one class work
for many types while the compiler still checks them.

```java
List<VisionPoseEstimate> accepted = new ArrayList<>();
Optional<Pose2d> pose = swerve.samplePoseAt(time);
Supplier<Rotation2d> heading = () -> Rotation2d.ZERO;
Map<Fault, Alert> alerts = new HashMap<>();
```

- `List<VisionPoseEstimate>` is a list that can only hold `VisionPoseEstimate`s. Adding a `String`
  is a compile error. Reading from it needs no cast.
- `Optional<Pose2d>` is "a `Pose2d` or nothing".
- `Map<Fault, Alert>` has two type parameters: the key type and the value type.
- The empty `<>` on the right is the **diamond**. Java fills in the types from the left side.
- Type arguments must be objects. For numbers write `List<Double>`, not `List<double>`. Java boxes
  `double` to `Double` for you.

## Collections

Collections hold groups of objects. Import them from `java.util`.

| Type | What it is | Use it for | Repo example |
| --- | --- | --- | --- |
| `List<T>` | Ordered, allows duplicates, indexed from 0 | Items in order | `List<VisionPoseEstimator> _cameras` |
| `ArrayList<T>` | The usual `List` implementation | `new ArrayList<>()` | `_acceptedEstimates` |
| `Set<T>` | No duplicates, no order | "Have I seen this?" | `Set<Fault> _faults = new HashSet<>()` |
| `HashSet<T>` | The usual `Set` implementation | `new HashSet<>()` | `_detectedTags` |
| `Map<K, V>` | Key to value lookup | Find by name or id | `Map<Fault, Alert> alerts = new HashMap<>()` |

Declare the variable with the interface (`List`, `Set`, `Map`) and create it with a class
(`ArrayList`, `HashSet`, `HashMap`).

```java
List<String> names = new ArrayList<>();
names.add("front");
names.add("back");
String first = names.get(0);        // "front"
int n = names.size();                // 2
boolean has = names.contains("back"); // true

for (String name : names) {
  System.out.println(name);
}

Map<String, Integer> ids = new HashMap<>();
ids.put("front", 1);
int id = ids.get("front");           // null (and a crash) if the key is missing
ids.computeIfAbsent("back", k -> 2); // adds the value only when the key is missing
```

`FaultsTable` uses `computeIfAbsent` with a lambda to build an `Alert` the first time it sees a fault.

### List.of and other immutable factories

```java
private final List<VisionPoseEstimator> _cameras = List.of(_frontCam, _backCam);
```

`List.of(...)` builds a list that **cannot be changed**. `add` on it throws an exception. That is
the point: a list of constants should stay constant. `Set.of` and `Map.of` work the same way. Use
`new ArrayList<>()` when you need to add and remove.

!!! warning "Nulls and List.of"
    `List.of` and `Set.of` reject `null` elements. Another reason we avoid null.

## Streams

A **stream** processes a collection as a pipeline: start, transform, finish. We use them in a few
places and keep them short. From `Swerve.java`:

```java
private final List<LimelightCamera> _limelights =
    VisionConstants.limelights.stream()
        .map(c -> new LimelightCamera(c, FieldConstants.field))
        .toList();
```

- `.stream()` starts the pipeline.
- `.map(...)` turns each element into another (here a constants record into a camera).
- `.toList()` finishes and gives an unmodifiable `List`.

And for logging:

```java
DogLog.log("Swerve/Accepted Estimates",
    _acceptedEstimates.stream().map(VisionPoseEstimate::pose).toArray(Pose3d[]::new));
```

`toArray(Pose3d[]::new)` collects into an array of the right type, because the logging call wants
`Pose3d[]`. `Pose3d[]::new` is a method reference to the array constructor.

Other common steps: `.filter(x -> x.isGood())` keeps matching elements, `.count()` counts them.

!!! tip "Streams allocate"
    Each stream creates objects. That is fine in setup code (building `_limelights` once). In code
    that runs every 20 ms, prefer a plain `for` loop, because garbage collection pauses hurt a tight
    loop. Do not add streams to hot paths without asking a mentor.

## var

`var` lets the compiler pick the local variable's type from the right-hand side:

```java
var traj = loaded.get();
var speeds = getState().Velocity;
final var currentLimitConfigs = new CurrentLimitsConfigs();
```

The variable is still strongly typed. `var` only saves typing. It works for **locals** only, not
fields or parameters, and the right side must show the type. Avoid it when the type is not obvious
from the line (`var x = compute();`), so a reader can follow.

## Try it

!!! example "Exercise 1: method reference or call?"
    `scale` takes a `DoubleSupplier`. Which of these is correct, and what does the wrong one do?
    ```java
    stick.scale(_swerve::getDriverTranslationalVelocity)
    stick.scale(_swerve.getDriverTranslationalVelocity())
    ```

!!! example "Exercise 2: effectively final"
    This does not compile. Fix it without changing what it prints.
    ```java
    int total = 0;
    List<Integer> nums = List.of(1, 2, 3);
    nums.forEach(n -> total += n);
    ```

!!! example "Exercise 3: a stream"
    Given `List<String> names = List.of("front", "back")`, write a stream that gives a
    `List<Integer>` of each name's length.

??? note "Answers"
    1. The first. The second calls the method once and passes one `double`. If the overload for a
       plain `double` exists, the number never updates when the driver changes it.
    2. Use a loop: `for (int n : nums) total += n;` or `int total = nums.stream().mapToInt(n -> n).sum();`.
    3. `names.stream().map(String::length).toList()`.

Back to [Java basics](basics.md), or on to [Commands v3](../guides/commands-v3.md).
