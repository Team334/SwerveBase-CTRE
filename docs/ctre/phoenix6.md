# CTRE Phoenix 6

Phoenix 6 is CTRE's library for its CAN devices. This page covers the parts this repo uses: the
devices, CAN buses, configs, status signals, control requests, Phoenix Pro, current limits, the
swerve API, simulation, logging and fault checks.

!!! note "Checked against"
    Phoenix 6 `26.70.0-alpha-2` (the 2027 alpha), read from the jar and its sources in the Gradle
    cache. CTRE's website (`v6.docs.ctr-electronics.com`) still mostly describes the 2026 release
    on the roboRIO. When the website and the jar disagree, trust the jar, and expect changes before
    the 2027 season.

## The devices we use

| Device | Phoenix class | In this repo |
|---|---|---|
| TalonFX motor controller, built into Kraken motors | `TalonFX` | 8 swerve motors: one drive and one steer per module. The drive motors are Kraken X60 (`MotorConstants.krakenX60`); confirm the steer motor model on the robot |
| CANcoder (absolute magnetic encoder) | `CANcoder` | 1 per module; gives the steer angle at power-on |
| Pigeon 2 gyro | `Pigeon2` | Robot heading, `kPigeonId = 1` in `TunerConstants` |

The **Pigeon 3.0** also uses the `Pigeon2` class, so swapping one in needs no code change. Tuner X
support is limited, though; read section 6 of [Tuning swerve](../tuning/swerve.md) first.

You don't construct the swerve devices yourself. `TunerSwerveDrivetrain` passes `TalonFX::new` and
`CANcoder::new` to CTRE's `SwerveDrivetrain`, which creates every device from `TunerConstants`. To
reach one, ask the drivetrain: `getModule(0).getDriveMotor()`, `getSteerMotor()`, `getEncoder()`,
`getPigeon2()`.

## CAN buses and `CANBus`

A **CAN bus** (Controller Area Network) is a twisted pair of signal wires, CAN High and CAN Low,
shared by a group of devices. When a CANcoder sends its angle, every device on that bus sees the
message, called a *frame*. Each device uses the frames it needs. Set each Phoenix device's ID in
[Phoenix Tuner X](tuner-x.md). IDs must be unique among devices of the same type on the same bus.

Teams sometimes call the wiring a **CAN loop**. Wire it as a line from one device to the next,
with one 120 Ω resistor across High and Low at each physical end. Leave the two ends separate.
A built-in terminator counts toward the two. For example, if the CANivore sits at one end, its
terminator can be enabled in Tuner X. [Chief Delphi CAN wiring overview][can-basics] ·
[CTRE termination settings][can-termination]

### CAN 2.0 and CAN FD

| On an FRC robot | CAN 2.0 (Classic CAN) | CAN FD (CAN with Flexible Data Rate) |
|---|---|---|
| Data in one frame | Up to 8 bytes | Up to 64 bytes |
| Bit rate | 1 Mbit/s throughout the frame | Devices decide who sends next at the nominal rate (arbitration). The sender can then switch to a faster rate for the data. |
| Example | The roboRIO's built-in CAN port or a SystemCore port in classic mode | A SystemCore port configured for 5 Mbit/s FD, or a CANivore with compatible CTRE devices at 10 Mbit/s FD |

Larger frames and a faster data phase leave more time on the wire for other updates. That matters
on swerve, where wheel positions and gyro readings arrive many times per second.
[Bosch CAN FD overview][can-fd] · [Chief Delphi CAN wiring overview][can-basics]

**Can a PDH share the swerve bus?** A REV Power Distribution Hub (PDH) running classic-only firmware can share a
classic bus with FD-capable devices when everyone sends classic frames at 1 Mbit/s. Keep the PDH
on a separate classic bus if swerve uses FD. Devices don't negotiate a common speed. A classic-only
device that sees an FD frame, or an FD device set to the wrong data rate, can transmit an error
frame. Repeated errors can interrupt communication for the entire bus, including the drive motors.
[Chief Delphi explanation of mixed buses][can-compat]

### Choosing a bus on SystemCore

SystemCore has five independent onboard CAN ports. They start in classic mode. With
the 2027 WPILib bus-mode update, enabling 5 Mbit/s FD on a port also switches its periodic
heartbeat to an FD frame. A classic-only device on that port can therefore cause errors even
before you command a motor. If the robot uses MotionCore, reserve `CAN_S0` for its dedicated
8 Mbit/s link. Verify support for the chosen data rate in the installed WPILib, vendor library
and device firmware before moving a mechanism onto native FD.
[WPILib bus-mode change][wpilib-can-mode] · [SystemCore compatibility details][can-compat]

A **CANivore** is CTRE's USB-to-CAN-FD adapter. It creates a separate bus for supported CTRE
devices. Plugging it into USB leaves the controller's onboard buses and their devices independent.
FIRST's rule preview allows the CANivore to add a bus in 2027. For 2028, FIRST plans to require
buses to originate on SystemCore, while allowing a CANivore as a node.
[CTRE CANivore][canivore] · [FIRST rule preview][canivore-rules]

### How this repo selects the swerve bus

In Phoenix 6 `26.70.0-alpha-2`, construct a TalonFX with `new TalonFX(id, bus)`. CANcoder and
Pigeon2 use the same pattern. Code upgrading from 2026 must pass an explicit `CANBus` instead
of passing only an ID or a bus name string. The `CANBus` selects the interface the device is wired to.
Setting a native port's operating mode is a separate operation. [Phoenix 6 CANBus API][phoenix-canbus]

| You write | Phoenix selects |
|---|---|
| `new CANBus()` | The system default, `can_s2` on SystemCore or `*` (any CANivore) on Windows |
| `new CANBus(CANPort.CAN_S1)` | SystemCore's onboard `can_s1` bus. Use the `CANPort` value for the physical port, from `CAN_S0` through `CAN_S4`. Import `org.wpilib.hardware.bus.CANPort`. |
| `new CANBus("swerve")` | The CANivore named `swerve` in Tuner X. A CANivore serial number also works. |

`TunerConstants` puts the whole drivetrain on one bus:

```java
// CAN bus that the devices are located on;
// All swerve devices must share the same CAN bus
public static final CANBus kCANBus = new CANBus("swerve");

public static final SwerveDrivetrainConstants DrivetrainConstants =
    new SwerveDrivetrainConstants()
        .withNetwork(kCANBus)
        .withPigeon2Id(kPigeonId)
        .withPigeon2Configs(pigeonConfigs);
```

!!! tip "Check the bus before the first drive"
    Select `swerve` in Tuner X and count **8 TalonFX motor controllers, 4 CANcoders and 1 Pigeon**.
    All 13 must appear on that bus. If they're on a native port, set `kCANBus` to the matching
    `CANPort`. To check whether Phoenix sees FD, read `TunerConstants.kCANBus.isNetworkFD()`.

CTRE's default odometry rate is **250 Hz on FD** and **100 Hz on classic CAN** when you leave
the rate unspecified or set it to zero. Team 334 explicitly requests 250 Hz with
`SwerveConstants.odometryFrequency`. That sets how often odometry runs. If you move swerve to
classic CAN, revisit the requested rate and check bus utilization and failed odometry reads.
[CTRE swerve API][swerve-odometry]

[can-basics]: https://www.chiefdelphi.com/t/what-is-a-can-bus-can-loop-can-fd-and-canivore-and-how-do-they-work/527056
[can-termination]: https://v6.docs.ctr-electronics.com/en/latest/docs/canivore/canivore-config.html
[can-fd]: https://www.bosch-semiconductors.com/products/ip-modules/can-protocols/can-fd/
[can-compat]: https://www.chiefdelphi.com/t/can-fd-and-can-2-0-compatibility-can-topology-question/527023/5
[wpilib-can-mode]: https://github.com/wpilibsuite/allwpilib/pull/9837
[canivore]: https://store.ctr-electronics.com/products/canivore
[canivore-rules]: https://www.firstinspires.org/community-blog/2026-event-robot-rule-preview-for-2027-season-part-1
[phoenix-canbus]: https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/CANBus.html
[swerve-odometry]: https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/swerve/SwerveDrivetrain.html

## Configs

A **config** is a setting stored on the device: inverts, gains, current limits, sensor ratios.
Robot code applies its configs at startup, so a replaced motor gets the right settings
automatically.

`TalonFXConfiguration` holds every config group for a TalonFX (`MotorOutput`, `CurrentLimits`,
`Slot0` to `Slot2`, `Feedback`, `TorqueCurrent`, and more). Build one with `with...` methods, as
`TunerConstants` does:

```java
new TalonFXConfiguration()
    .withCurrentLimits(
        new CurrentLimitsConfigs()
            .withSupplyCurrentLimit(Amps.of(40))
            .withSupplyCurrentLowerTime(0)
            .withSupplyCurrentLimitEnable(true));
```

Every device has a **configurator** for sending and reading configs:

- `motor.getConfigurator().apply(config)` sends configs to the device.
- `motor.getConfigurator().refresh(config)` reads the device's current values into your object.

**Applying a whole `TalonFXConfiguration` writes every group in it.** Anything you didn't set goes
back to its default. Applying one group, like a `CurrentLimitsConfigs`, touches only that group.
That's why the `Swerve` constructor reads the front drive motors' current limits first, changes
one field and writes them back. This keeps the supply limit that `TunerConstants` set:

```java
CTREUtil.attempt(
    () -> frontLeftDriveConfigurator.refresh(currentLimitConfigs),
    getModule(0).getDriveMotor());
currentLimitConfigs.StatorCurrentLimit = SwerveConstants.frontSlipCurrent.in(Amps);
CTREUtil.attempt(
    () -> frontLeftDriveConfigurator.apply(currentLimitConfigs), getModule(0).getDriveMotor());
```

### Why config calls block, and what `CTREUtil.attempt` does

`apply` and `refresh` wait for the device to answer, up to
`ParentConfigurator.DefaultTimeoutSeconds` (0.100 s). They return a `StatusCode`, and a missing or
unpowered device makes them wait the full timeout and return an error.

`frc.lib.util.CTREUtil.attempt(action, device)` runs the action up to 5 times until it returns OK.
It reports success as an INFO fault and failure as an ERROR fault (with CTRE's error text), and it
returns `true` if the action failed. With a device missing, each call can block for about 0.5 s
(5 x 0.1 s). The `Swerve` constructor makes two such calls per front drive motor, so each unplugged
front drive motor adds about 1 s to boot.

The rule that follows: **apply configs at startup, never in a periodic loop.** A 100 ms wait inside
a 20 ms robot loop causes loop overruns. (`calculateMotorMaxVelocityAndTorque` refreshes configs inside
a command, which is fine for a utility OpMode run on the bench.) Handle any `StatusCode` you get
back, as `attempt` does, so a failed apply shows up on the dashboard instead of silently leaving
old settings.

## Status signals

Every value a device reports is a `StatusSignal<T>`, where `T` is a WPILib unit type. For example,
`pigeon.getYaw()` returns `StatusSignal<Angle>` in degrees.

| Method | Returns |
|---|---|
| `getValue()` | The value as a unit measure (`Angle`, `Current`, ...) |
| `getValueAsDouble()` | The raw number in the signal's units |
| `getStatus()` | Whether the last update worked (a `StatusCode`) |
| `getTimestamp()` | When the value was measured |

**Refresh vs cached.** `getYaw()` is shorthand for `getYaw(true)`: it refreshes the signal (copies
in the newest value Phoenix has received over CAN) and returns the **same cached object** every
time. `getYaw(false)` returns that object without refreshing. Refreshing doesn't block; to wait for
a new value, use `waitForUpdate(timeoutSeconds)`.

Grab signals once with `false`, then refresh them together with `BaseStatusSignal.refreshAll(...)`.
That's one call for many signals, and the values line up in time. `FaultLogger` works this way.

**Update frequency.** Each device sends each signal at its own rate. The Pigeon's yaw defaults to
100 Hz. Signals you rarely read can be slowed to save CAN bandwidth: `signal.setUpdateFrequency(hz)`,
or `BaseStatusSignal.setUpdateFrequencyForAll(4, a, b, c)`, which is what `FaultLogger` does for
fault flags. `optimizeBusUtilization()` (on a device or the whole `SwerveDrivetrain`) slows every
signal you haven't given a frequency down to 4 Hz by default; this repo doesn't call it.

!!! tip "Don't read swerve motor signals for odometry"
    The swerve API reads module positions and the gyro on its own 250 Hz odometry thread. Use
    `getState()` (`Pose`, `Velocity`, `ModulePositions`, `RawHeading`, ...) instead of reading the
    motors yourself.

## Control requests

You command a motor with `motor.setControl(request)`. A **control request** is an object that
says what kind of output you want and the target. Create each request once as a field and update
it with `with...` methods every loop, so nothing is allocated in the loop:

```java
private final TorqueCurrentFOC _driveRequest = new TorqueCurrentFOC(0);
// ...
module.apply(_driveRequest.withOutput(_amps), _steerRequest.withPosition(0));
```

| Request | Target | Output | Good for | Needs Pro |
|---|---|---|---|---|
| `DutyCycleOut` | fraction, -1 to 1 | % of battery voltage | Quick tests; speed sags with the battery | No |
| `VoltageOut` | volts | volts | Open loop that ignores battery sag; SysId | No |
| `VelocityVoltage` | rotations/s | volts | Flywheels, rollers | No |
| `PositionVoltage` | rotations | volts | Holding a position without a profile (our SysId request holds steer at 0 with it) | No |
| `MotionMagicVoltage` | rotations | volts | Arms, elevators: a trapezoid profile from the `MotionMagic` configs | No |
| `MotionMagicVelocityVoltage` | rotations/s | volts | Velocity changes with limited acceleration | No |
| `MotionMagicExpoVoltage` | rotations | volts | Position with an exponential profile from `MotionMagicExpo_kV/kA` | No |
| `TorqueCurrentFOC` | amps | stator current | Commanding torque directly (finding a drive kS) | Yes |
| `VelocityTorqueCurrentFOC` | rotations/s | amps | Velocity loops that work in torque | Yes |

There are also `PositionTorqueCurrentFOC` and `MotionMagic...TorqueCurrentFOC` versions, plus
`NeutralOut`, `CoastOut` and `StaticBrake`.

**Gains follow the output type.** A `...Voltage` request's kP is in volts per unit of error. A
`...TorqueCurrentFOC` request's kP is in amps per unit of error. That's why our drive gains are in
amps. The `Slot` field picks which gain slot (0 to 2) a request uses. See
[Tuning mechanisms](../tuning/mechanisms.md) for what the gains mean.

## Phoenix Pro and FOC

**Phoenix Pro** is CTRE's paid license that unlocks extra features on a device. Licensing is done
in [Phoenix Tuner X](tuner-x.md). In the 26.70 API, these are marked as needing Pro:

- **FOC** (field-oriented control): `TorqueCurrentFOC` and its velocity, position and Motion Magic
  versions, and the `EnableFOC` flag on voltage and duty-cycle requests. CTRE says FOC gives about
  15% more peak power. `EnableFOC` defaults to `true`.
- `ClosedLoopOutputType.TorqueCurrentFOC` in the swerve API.
- Fused and synced CANcoder feedback (`SteerFeedbackType.FusedCANcoder`, `SyncCANcoder`).
- Time-synced signals on CAN FD.

Our setup, from `TunerConstants`:

- **Pro on the swerve motors.**
- **Drive:** `kDriveClosedLoopOutput = ClosedLoopOutputType.TorqueCurrentFOC`, so the drive
  closed-loop gains (`driveGains`) are in **amps**. They're 0 until kS and kP are tuned by hand,
  so auto, Drive To and drive-facing won't move the robot yet. Open-loop teleop works. See
  [Tuning swerve](../tuning/swerve.md).
- **Steer:** `ClosedLoopOutputType.Voltage`, gains in volts.
- **Steer feedback:** `SteerFeedbackType.RemoteCANcoder`, which doesn't need Pro.

!!! warning "Unverified"
    What a device does when code asks for a Pro feature it isn't licensed for isn't covered on
    CTRE's licensing page. Check the device's faults in Tuner X if a Pro request does nothing.

## Current limits

- **Stator current** flows through the motor windings. It's proportional to torque, so limiting it
  limits push and wheel slip.
- **Supply current** is drawn from the battery. Limiting it protects breakers and helps prevent
  brownouts (the battery voltage dropping so low the controller shuts things off).

Per CTRE, supply current never exceeds the stator limit and is often much lower.

| Config (`CurrentLimitsConfigs`) | CTRE default | Drive motors | Steer motors |
|---|---|---|---|
| `StatorCurrentLimit` | 120 A | 80 A (`kSlipCurrent`); front pair 120 A | 120 A (default) |
| `SupplyCurrentLimit` | 70 A | 40 A | 25 A |
| `SupplyCurrentLowerLimit` / `LowerTime` | 40 A after 1.0 s | lower time 0 (off) | lower time 0 (off) |

**Slip current.** `SwerveModuleConstants.SlipCurrent` (from `TunerConstants.kSlipCurrent`, 80 A,
still a TODO) overwrites the drive motors' `StatorCurrentLimit` *and* their peak forward and
reverse torque current. The `Swerve` constructor then raises only the front drive motors'
`StatorCurrentLimit` to `SwerveConstants.frontSlipCurrent` (120 A, also a TODO). The comment there
says the front should be *tighter*, but today's values make it looser. Also, under
`TorqueCurrentFOC` the 80 A torque-current peak still applies, because the stator limit is applied
"in addition to" the peak torque current. Settle both values when tuning slip current.

!!! danger "Never remove or bypass a current limit"
    `AGENTS.md` makes this a hard rule. Limits protect breakers, motors and the battery, and they
    keep wheels from slipping. Tune them, don't delete them.

## Neutral mode

**Neutral mode** is what a motor does when its output is zero or the robot is disabled:
`NeutralModeValue.Brake` (resists turning) or `Coast` (spins freely). The TalonFX default is Coast,
but the swerve API sets both drive and steer motors to Brake.

To change it at runtime, call `configNeutralMode(NeutralModeValue.Coast)` on the `SwerveDrivetrain`
or a `TalonFX`. (In 26.70 the TalonFX method is `configNeutralMode`; there's no `setNeutralMode`.)
It's a config, so it blocks; CTRE says not to call it periodically. A single request can override
it with `OverrideBrakeDurNeutral` or `OverrideCoastDurNeutral`.

## The CTRE swerve API

`SwerveDrivetrain<TalonFX, TalonFX, CANcoder>` creates the devices, runs odometry on its own
thread, fuses vision into a pose estimate, and turns a **swerve request** into module commands. The
class chain is `SwerveDrivetrain` -> `TunerConstants.TunerSwerveDrivetrain` -> `Swerve` (our
mechanism). `TunerConstants.createDrivetrain()` returns `new Swerve(...)`.

| Method | Use |
|---|---|
| `setControl(SwerveRequest)` | Drive with a request |
| `getState()` | Pose, velocity, module states, raw heading, odometry stats |
| `resetPose(Pose2d)` | Set where the robot is |
| `addVisionMeasurement(pose, time, stdDevs)` | Fuse a vision pose; the time must be on Phoenix's clock (`Utils.getCurrentTimeSeconds()`) |
| `setOperatorForwardDirection(Rotation2d)` | Which way "forward" is for field-centric driving |
| `registerTelemetry(state -> ...)` | Runs on the odometry thread after each update; keep it cheap |

| Request | What it does | Where we use it |
|---|---|---|
| `FieldCentric` | Joystick-style velocities relative to the field | `drive()` when field oriented |
| `RobotCentric` | Velocities relative to the robot | `drive()` when not field oriented |
| `ApplyFieldVelocity` | Field-relative `ChassisVelocities` plus wheel force feedforwards | Choreo paths, Drive To, wheel radius |
| `SwerveDriveBrake` | Points the wheels in an X to resist pushing | `brake()` (X button) |
| `FieldCentricFacingAngle`, `PointWheelsAt`, `Idle` | Other built-ins | Not used |
| `SysIdSwerveSteerGains`, `SysIdSwerveRotation` | SysId helpers | Steer and rotation SysId |

**`DriveRequestType`** chooses how the drive motors follow the request:

- `OpenLoopVoltage`: volts scaled from `kSpeedAt12Volts`. No drive gains needed. Teleop `drive()`
  uses this.
- `Velocity`: a closed velocity loop on each drive motor using `driveGains`. With
  `ClosedLoopOutputType.TorqueCurrentFOC`, its output is amps. Autos, Drive To and `driveFacing()`
  use this (`_fieldVelocitiesRequest.withDriveRequestType(DriveRequestType.Velocity)`).

`SteerRequestType` (`MotionMagicExpo` or `Position`) does the same for the steer motors.

**Native requests.** In 26.70 the built-in requests above (except `FieldCentricFacingAngle`,
`RobotCentricFacingAngle` and the `SysId...` ones) implement `SwerveRequest.NativeSwerveRequest`:
their math runs in CTRE's compiled library at the odometry rate, so you can't step into them with
the Java debugger. A request written in Java implements `apply(...)`, which the odometry thread
calls back. Inside it, `module.apply(driveRequest, steerRequest)` sends any control request to each
module's drive and steer motors, for example a `TorqueCurrentFOC` to the drive and a
`PositionVoltage` to the steer.

## Simulation

Phoenix simulates its devices on your PC; these are the `swsim` libraries in the vendordep. Each
device has a sim state (`talonFX.getSimState()`), and the swerve API simulates all modules with
`updateSimState(dtSeconds, supplyVoltage)`, using the inertia and friction values that
`TunerConstants` marks "only used for simulation".

`Swerve` runs that in a 200 Hz `Notifier` (`Constants.simNotifierFrequency`), faster than the
50 Hz robot loop, so the PID loops behave more like they do on the real motors:

```java
_simNotifier = new Notifier(() -> {
  final double currentTime = Utils.getCurrentTimeSeconds();
  double deltaTime = currentTime - _lastSimTime;
  _lastSimTime = currentTime;
  updateSimState(deltaTime, RobotController.getBatteryVoltage());
});
```

## Signal logging (hoot files)

`SignalLogger` records every status signal on the CAN buses into `.hoot` files, plus custom values
you write with `SignalLogger.writeString(...)` and `writeDouble(...)`. The `Robot` constructor calls
`SignalLogger.start()`, and the SysId routines write `state` and
`rotational_rate`.

From the 26.70 API docs:

- On SystemCore, logs go to a `logs` folder on the first USB flash drive found, or to
  `/home/systemcore/logs` if there's none. `SignalLogger.setPath(...)` changes this.
- Auto logging is on by default on SystemCore and in simulation; we start it explicitly anyway.
- During an FRC match, the file is renamed with the event name, match type and match number.

To read a `.hoot` file, convert it to WPILOG with Tuner X's Log Extractor (see
[Phoenix Tuner X](tuner-x.md)). Logs with Pro-licensed devices export every signal; others export a
limited set. See also [Logging and debugging](../logging-and-debugging.md).

## Fault checks for CTRE devices

`frc.lib.fault.FaultLogger` has a `register` overload for each CTRE type. `Swerve` registers
everything it owns:

```java
for (SwerveModule<TalonFX, TalonFX, CANcoder> module : getModules()) {
  FaultLogger.register(module.getDriveMotor());
  FaultLogger.register(module.getSteerMotor());
  FaultLogger.register(module.getEncoder());
}
FaultLogger.register(getPigeon2());
FaultLogger.register(TunerConstants.kCANBus);
```

| Registered | Checks |
|---|---|
| `TalonFX` | Hardware fault (error); boot during enable, device temp, processor temp, undervoltage (warnings) |
| `CANcoder` | Hardware fault and bad magnet (errors); boot during enable, undervoltage (warnings) |
| `Pigeon2` | Hardware fault (error); boot during enable, undervoltage (warnings) |
| `CANBus` | Logs `CANBus/<name>/Utilization`, `Bus Off Count`, `Tx Full Count`, `REC`, `TEC`; error if the bus status isn't OK |

How it works:

1. `register` grabs each fault signal with `refresh = false` and sets them to 4 Hz with
   `setUpdateFrequencyForAll` (inside `CTREUtil.attempt`).
2. It groups the signals by CAN bus.
3. `Robot` runs `FaultLogger.update()` once a second (`addPeriodic(FaultLogger::update, 1)`). Each
   bus's group is refreshed with one `BaseStatusSignal.refreshAll(false, ...)`. Passing `false`
   turns a dead bus into one fault instead of console spam every poll.

Faults are named with `CTREUtil.getName`, for example `TalonFX (1 - swerve)`. When you add a
mechanism with CTRE devices, register them in its constructor the same way and wrap its config
applies in `CTREUtil.attempt`.
