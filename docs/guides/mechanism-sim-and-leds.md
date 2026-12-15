# Mechanism sim and LEDs

How to simulate a mechanism and see it move, and how to drive an LED strip, in WPILib 2027. The
example code is `ExampleArm` and `Leds` in `frc.robot.mechanisms`, and the sim helper is
`frc.lib.sim.TalonFXSim`.

!!! warning "Pre-release software"
    Checked against WPILib `2027.0.0-alpha-8` and Phoenix 6 `26.70.0-alpha-2`.

## What changed from 2026

| 2026 | 2027 |
|---|---|
| `SmartDashboard.putData("Arm", mechanism2d)` | `SmartDashboard` is gone. `Mechanism2d` is a `TelemetryLoggable`: log it with `DogLog.log("Arm/Mechanism", mechanism2d)` |
| `LinearSystemId.createSingleJointedArmSystem(...)` | `Models.singleJointedArmFromPhysicalConstants(...)` (`org.wpilib.math.system.Models`) |
| `LinearSystemId.createDCMotorSystem(...)` | No DC-motor factory. `Models.singleJointedArmFromPhysicalConstants(motor, J, gearing)` has the same dynamics (no gravity), so build a `DCMotorSim` from it |
| `ElevatorSim.getPositionMeters()` | `getPosition()` (and `getVelocity()`) |
| `LEDPattern.kOff`, `Color.kRed` | `LEDPattern.OFF`, `Color.RED` |
| `AddressableLED.start()` | Gone: `setData(buffer)` sends the colors |

`Mechanism2d`, `MechanismLigament2d` and the physics sims (`DCMotorSim`, `ElevatorSim`,
`SingleJointedArmSim`, `FlywheelSim`) keep their names. They're in `org.wpilib.smartdashboard` and
`org.wpilib.simulation`.

## Simulating a mechanism

In sim there's no real motor, so something has to pretend to be the physics. `TalonFXSim` does that
for one TalonFX. On its own thread at 200 Hz (`Constants.simNotifierFrequency`), it:

1. gives the simulated motor the battery voltage,
2. puts the motor's output voltage into a WPILib physics sim and steps it,
3. writes the physics sim's position and velocity back to the motor's rotor.

So your mechanism code runs exactly as on the robot: it sends control requests to the TalonFX and
reads its position, and the physics sim answers. It's the same pattern `Swerve` uses for the drive,
and the same sim loop R2026 copied into each mechanism.

```java
var armSim =
    new SingleJointedArmSim(
        MotorConstants.krakenX60,
        gearRatio,
        SingleJointedArmSim.estimateMOI(lengthMeters, massKg),
        lengthMeters,
        minAngleRad,
        maxAngleRad,
        true, // simulate gravity
        startAngleRad);

_sim =
    new TalonFXSim(
        getName(), _motor, armSim, armSim::getAngle, armSim::getVelocity, gearRatio / (2 * Math.PI));
```

The last argument converts the physics sim's unit into **rotor rotations**:

| Mechanism | Physics sim | Position, velocity | Rotor rotations per unit |
|---|---|---|---|
| Arm, wrist, pivot | `SingleJointedArmSim` | `getAngle`, `getVelocity` (rad) | `gearRatio / (2 * Math.PI)` |
| Elevator | `ElevatorSim` | `getPosition`, `getVelocity` (m) | `gearRatio / (2 * Math.PI * drumRadiusMeters)` |
| Roller, flywheel, turret | `DCMotorSim` built from `Models.singleJointedArmFromPhysicalConstants(motor, J, gearing)` | `getAngularPosition`, `getAngularVelocity` (rad) | `gearRatio / (2 * Math.PI)` |

Create it only in simulation (`if (Robot.isSimulation())`), after applying the motor's configs:
it reads the motor's inversion so an inverted motor still drives the physics forward. Close it in
the mechanism's `close()` so its thread stops.

!!! note "Testing in sim"
    CTRE's simulated devices run on the computer's real clock, not on the test's stepped time. A
    test that needs a motor to move must give it real time: `ExampleArmTest` steps with
    `fastForward(1)` plus `Timer.delay(0.02)` each tick. Simulated CTRE devices also outlive each
    test and keep their last control request, so put a motor in neutral at the start of a test.

## Seeing it: Mechanism2d

A `Mechanism2d` is a stick drawing of a mechanism. `ExampleArm` makes one with a root at the pivot
and one ligament (a line) for the arm, and turns the ligament to the measured angle every loop:

```java
_ligament =
    _mechanism
        .getRoot("Pivot", 0.5, 0.5)
        .append(new MechanismLigament2d("Arm", lengthMeters, 0));

// in periodic()
_ligament.setAngle(getAngle().in(Degrees));
DogLog.log(getName() + "/Mechanism", _mechanism);
```

Open AdvantageScope, connect to the simulator (or a log), open a **Mechanism** tab, and drag in
`ExampleArm/Mechanism`. Because it shows the *measured* angle, the same view works on the real
robot.

Each mechanism owns its own `Mechanism2d`. For mechanisms stacked on each other (an arm on an
elevator), use one shared `Mechanism2d` and append the arm's ligament to the elevator's.

## Using `ExampleArm`

`ExampleArm` is a template: copy it for a real arm and change `Constants.ExampleArmConstants`. Every
value there (CAN ID, gear ratio, length, mass, limits, kP, kG) is a placeholder. It isn't created in
`Robot`, because `AGENTS.md` says never to run hardware on a guessed CAN ID. To try it, add it to
`Robot`:

```java
private final ExampleArm _arm = new ExampleArm();

// in configureDriverBindings()
_driverController.b().onTrue(_arm.moveTo(Degrees.of(45)));

// in robotPeriodic(), next to _swerve.periodic() (v3 has no automatic periodic)
_arm.periodic();

// in close()
_arm.close();
```

`moveTo` uses a TalonFX `PositionVoltage` with an `Arm_Cosine` kG, so the motor holds the arm up
against gravity. `SensorToMechanismRatio` is the gear ratio, so positions are in arm rotations.
Soft limits at `minAngle` and `maxAngle` stop a target outside the range at the edge instead of
driving into the hard stop. On the real robot the motor's position is set to `startAngle` at boot,
so the arm must be resting at `startAngle` (usually on its lower stop) when the robot turns on.
See [Tuning mechanisms](../tuning/mechanisms.md) for kG and kP on a real arm.

## LEDs

### Wiring

SystemCore drives addressable LEDs from its **Smart I/O** ports. Per the WPILib docs: connect the
strip's DATA pin to the SIGNAL pin of a Smart I/O connector, and power the strip from a good-quality
external 5 V regulator. Only WS2812B-compatible LEDs work (the timing is fixed), so WS2815 and
DotStar strips don't.

!!! warning "Unverified"
    Which `AddressableLED` channel number maps to which physical Smart I/O port isn't in the alpha-8
    docs. `Constants.Ports.ledChannel` (0) and `ledCount` (60) are TODOs: confirm both on the robot.

### Using `Leds`

`Leds` owns one strip. A command shows an `LEDPattern`, redrawn every loop so moving patterns
animate. When no command uses the LEDs, they're off. It also runs while the robot is disabled, so
the strip can show status before a match.

```java
private final Leds _leds = new Leds();

// examples
_leds.show(LEDPattern.solid(Color.RED));                              // solid color
_leds.show(LEDPattern.solid(Color.ORANGE).blink(Seconds.of(0.2)));   // blink
_leds.show(LEDPattern.solid(Color.BLUE).breathe(Seconds.of(2)));     // fade in and out
_leds.show(LEDPattern.rainbow(255, 128).scrollAtRelativeVelocity(Hertz.of(1)));
_leds.show(LEDPattern.solid(Color.GREEN).mask(LEDPattern.progressMaskLayer(() -> 0.6))); // 60 % bar
```

Use them like any command: bind one to a trigger (`intakeHasPiece.whileTrue(_leds.show(...))`), or
fork one from a coroutine. Close `_leds` in `Robot.close()`.

!!! note "Colors"
    WPILib's named colors are the HTML colors: `Color.GREEN` is (0, 128, 0), not (0, 255, 0). Use
    `new Color(r, g, b)` for an exact value.

## Threads

Most robot code, including vision, runs on the **main loop** (20 ms). `Swerve.periodic()` reads each
camera's new frames, filters them and adds them to the pose estimator. Other things run on their own
threads:

- **NetworkTables** receives camera results in the background and queues them, so a slow loop delays
  vision frames but doesn't lose them.
- **CTRE odometry** runs at 250 Hz on its own thread.
- **Sims** (`Swerve`'s and each `TalonFXSim`) run at 200 Hz on their own threads.

If the loop gets slow, check the `Timing/...` keys in the log (for example `Timing/Swerve/periodic()`)
before moving anything to another thread: code on another thread has to be made thread-safe.
