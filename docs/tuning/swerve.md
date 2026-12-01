# Tuning swerve

Order matters; each step depends on the one before:

1. Phoenix Tuner X swerve generator → `TunerConstants` (IDs, offsets, inversions, ratios)
2. Wheel radius characterization
3. SysId: drive (translation), steer, rotation
4. Chassis MOI and max speed/torque (for Choreo)
5. Slip current and pose PID (autos)

Read [Tuning mechanisms](mechanisms.md) first for what the gains mean and how to read SysId results.

## 1. Phoenix Tuner X swerve generator

([CTRE: Tuner X swerve project generator](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/index.html))

1. **Create the project**: wheel radius in inches (a measured guess is fine; step 2 measures it
   properly), front-left to front-right and front-left to back-left distances (inches), module type
   (or Custom with drive/steer ratios).
2. **Configure modules**: pick each module's CANcoder, steer motor and drive motor.
3. **Encoder calibration**: line up all modules, **bevel gears facing the robot's center**, then
   calibrate the CANcoder offsets. It's important the bevel gears all face the same way.
4. **Validate**: *Verify Steer* (modules should turn counter-clockwise seen from above) and
   *Verify Drive* (confirms offsets and drive inversions). Battery above 11 V.
5. **Generate only TunerConstants**.

This project's `TunerConstants` is customized: `createDrivetrain()` returns our `Swerve`, the
generated drivetrain class is `TunerSwerveDrivetrain`, and Phoenix 26.70 uses
`withNetwork(kCANBus)`. **Don't replace the whole file**; copy the new values (CAN IDs, encoder
offsets, inversions, gear ratios, module locations) into the existing one.

Also set `kSlipCurrent` (default 120 A) and `kSpeedAt12Volts` (theoretical free speed).

## 2. Wheel radius characterization

The wheel radius sets how far the robot thinks it drove, so it affects odometry and autos. It
changes as treads wear or are swapped, so redo it after replacing tread.

How it works: the robot spins slowly in place; the gyro measures how far the robot turned, the drive
encoders measure how far the wheels rolled, and
`wheelRadius = gyroRotation × driveBaseRadius / wheelRotation`.

1. Put the robot **on carpet** (hard floors give wrong results) with room to spin.
2. Select the **Wheel Radius Characterization** utility OpMode and **Enable**. The modules point
   tangentially, wait 1.5 s, then the robot rotates slowly.
3. Let it turn **at least one full rotation**, then **Disable**.
4. An info alert shows `Wheel Radius Inches: <value>` (in AdvantageScope's alerts or the console).
5. Put it in `TunerConstants.kWheelRadius`.

## 3. SysId

Three routines, each split into four utility OpModes (group **SysId** in `SysIdOpModes`), one per
test: `<Routine> Forward Quasistatic`, `Reverse Quasistatic`, `Forward Dynamic`, `Reverse Dynamic`.

| Routine | What it moves | Gives |
|---|---|---|
| Translation | drives all modules forward/back (4 V step) | **drive** gains → `TunerConstants.driveGains` |
| Steer | spins the steer motors in place, drive coasting (7 V step) | **steer** gains → `TunerConstants.steerGains` |
| Rotation | spins the robot in place (π rad/s step) | heading gains, and kA per module for the MOI calculator |

Comment out the routines you aren't using in `SysIdOpModes` to keep the DS list short.

### Running

- **Space**: translation needs at least 10 ft, ideally 20 ft, of open floor in the direction it
  drives. It can't be characterized on blocks.
- Run a routine's four OpModes one after another: select one, Enable, let it finish (or Disable
  early if it runs out of room), then the next. If a test runs out of room or hits something, the
  data is bad: lower the timeout (`SysIdRoutine.Config` in `Swerve`) and re-run.
- One routine per log. `SignalLogger` starts with the robot, so run all four tests of a routine
  without restarting, then power-cycle or restart robot code before the next routine to start a new
  `.hoot` file.

### Getting the data into SysId

1. **Tuner X → Log Extractor**: download the `.hoot`, convert to **WPILOG**
   ([CTRE Log Extractor](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tools/log-extractor.html)).
2. **SysId tool**: open the `.wpilog`. **Test State** = the `state` string entry.
3. Motor entries:
   - **Translation**: one drive motor's **Position**, **Velocity**, **MotorVoltage**. Units:
     rotations. CTRE drive gains act on **rotor rotations (before the gear ratio)**, so use the
     motor's raw rotor values as-is; don't scale by the gear ratio.
   - **Steer**: one steer motor's Position / Velocity / MotorVoltage. CTRE steer gains act on
     **azimuth rotations (after the gear ratio)**.
   - **Rotation**: `rotational_rate` takes the voltage role (it's the requested rad/s).

   TODO: CTRE doesn't document exactly which entries and unit settings to pick for swerve. Check
   the first results against the `kV ≈ 12 V / free speed` sanity check before trusting them.
4. Analysis type **Simple Motor**. Load, then check the diagnostics.

### Reading the results

- **Select the values that were actually measured** (the right motor, the right test entries).
  Wrong entries are the most common cause of nonsense gains.
- **R²**: closer to 1 is better ("north of 0.9" is a good fit). More samples make it more
  meaningful.
- **Read the slope**: on the quasistatic plot, voltage vs velocity should be a straight line; the
  slope is kV.
- **Distorted results** (curved quasistatic plot, huge or negative gains): reduce the test duration
  so the robot doesn't hit anything or slip, make sure the floor is clear, and re-run. CTRE swerve
  data often gives a negative kS; if the rest looks right, use a small positive kS instead.

### Where the gains go

```java
// TunerConstants
private static final Slot0Configs driveGains =
    new Slot0Configs().withKP(0.1).withKS(<kS>).withKV(<kV>);       // drive: kS, kV (kA rarely)
private static final SlotConfigs steerGains =
    new SlotConfigs().withKP(<kP>).withKD(<kD>).withKS(<kS>).withKV(<kV>) /* ... */;
```

- **Drive**: always use kS and kV; kA is usually unnecessary. Keep drive kP small (it fixes speed
  error); raise it if the robot can't hold speed under load.
- **Steer**: the PID matters most. Raise kP until modules snap to angle without buzzing, add kD to
  stop overshoot. kS/kV help but are often optional.
- Both use `ClosedLoopOutputType.Voltage` here, so SysId's voltage gains apply directly. Switching to
  `TorqueCurrentFOC` (Phoenix Pro) needs different gains.

## 4. Chassis MOI and Choreo limits

Choreo needs the robot's moment of inertia (MOI) and motor limits to plan realistic paths.

**MOI**:
1. From the **Rotation** SysId log, get kA (volts per rad/s² of chassis rotation) for **each drive
   motor**, in the order front-left, front-right, back-left, back-right.
2. Enter them in the tunable `Calculator/Angular kA Per Module` (AdvantageScope tuning mode).
3. Run the **Calculate Chassis MOI** utility OpMode. An info alert shows `Chassis MOI: <value>`
   (kg·m²).
4. Put it in `SwerveConstants.moi` and in Choreo's robot config.

TODO: confirm the exact SysId setup used to get per-motor angular kA (each drive motor's voltage
against the gyro's yaw rate is the likely one).

**Max speed and torque**: run **Calculate Motor Max Speed/Torque**. It reports max motor speed (rpm)
and torque from the current limits, scaled by `Calculator/Headroom` (default 0.8 so pose correction
has room). Put those in Choreo's robot config.

## 5. Slip current and autos

- **Slip current** (`TunerConstants.kSlipCurrent`, front slip current in `SwerveConstants`): the
  stator current where wheels start slipping. Push against a wall, slowly raise output, and watch
  current when wheel speed jumps while the robot stays still.
- **Pose PID** (how hard autos correct toward the path): tunables `Tuning/Pose Translation kP/kD` and
  `Tuning/Pose Rotation kP/kD`, all 0 to start. Run an auto, raise kP until the robot tracks the
  path without wobbling, add a little kD if it oscillates, then copy the values into
  `SwerveConstants`.
