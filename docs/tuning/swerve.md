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

Three routines, each split into four utility OpModes (group **Swerve SysId** in `SysIdOpModes`), one per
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
   - **Translation**: one drive motor's **Position**, **Velocity**, and `torque_current_amps` (or
     that motor's **TorqueCurrent**) in the voltage role. The drive closes its loop in
     `TorqueCurrentFOC`, so this test drives in **amps**, not volts, and the gains come out in amps.
     Units: rotations. CTRE drive gains act on **rotor rotations (before the gear ratio)**, so use
     the motor's raw rotor values as-is; don't scale by the gear ratio. Constant current is
     constant acceleration, so disable early if the robot runs out of room.
   - **Steer**: one steer motor's Position / Velocity / MotorVoltage. CTRE steer gains act on
     **azimuth rotations (after the gear ratio)**.
   - **Rotation**: `rotational_rate` takes the voltage role (it's the requested rad/s).

   TODO: CTRE doesn't document exactly which entries and unit settings to pick for swerve. Check
   the first steer results against the `kV ≈ 12 V / free speed` sanity check before trusting them
   (that check doesn't apply to the amp-based drive gains).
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
    new Slot0Configs().withKP(<kP>).withKS(<kS>).withKA(<kA>);      // drive, in amps
private static final SlotConfigs steerGains =
    new SlotConfigs().withKP(<kP>).withKD(<kD>).withKS(<kS>).withKV(<kV>) /* ... */;
```

- **Drive** (`TorqueCurrentFOC`, amps): kS (amps to break friction) and kA (amps per rot/s²) do the
  work. kV is usually near 0, because current sets torque, not speed. kP is in amps per rot/s and
  ends up much larger than a voltage kP would. The drive gains are 0 until this is done, so auto,
  Drive To and drive-facing won't move the robot. Open-loop teleop driving still works.
- **Steer**: the PID matters most. Raise kP until modules snap to angle without buzzing, add kD to
  stop overshoot. kS/kV help but are often optional.
- Steer uses `ClosedLoopOutputType.Voltage`, so SysId's voltage gains apply directly. Drive uses
  `TorqueCurrentFOC` (Phoenix Pro), so its gains are in amps.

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

## 6. Swapping to a Pigeon 3.0

The Pigeon 3.0 runs on the `Pigeon2` API (Phoenix 6 26.3.1 or newer), so no code changes: keep
`withPigeon2Id` in `TunerConstants` and only change `kPigeonId` if the new one isn't on that ID.
Tuner X can't edit Pigeon 3 configs, plot it, or run its Self Test until CTRE's 2027 API; mount
calibration does work. If a firmware update fails with `InvalidCrfFileSzInvalid`, the Phoenix doing
the update is older than 26.3.1: flash it from Tuner X on a laptop over a CANivore instead.

After the swap:

1. Flash the latest Pigeon 3 firmware and run **mount calibration** in Tuner X.
2. **Direction**: turn the robot counterclockwise by hand. `Swerve/Raw Heading` must go **up**
   (CCW+). If it goes down, the mount calibration is wrong.
3. **Drift and scale**: spin the robot 10 full turns by hand and stop where it started.
   `Swerve/Onboard IMU/Pigeon Turned Since Boot (deg)` should read close to 3600, and
   `Drift vs Pigeon (deg)` shows how far the SystemCore IMU disagrees.
4. Re-run **Wheel Radius Characterization** (section 2). It uses the gyro, so the radius should
   match what you had with the old Pigeon. If it doesn't, the new gyro's scale is off.
