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

Each routine is split into four utility OpModes (group **Swerve SysId** in `SysIdOpModes`), one per
test: `<Routine> Forward Quasistatic`, `Reverse Quasistatic`, `Forward Dynamic`, `Reverse Dynamic`.

| Routine | What it moves | Gives |
|---|---|---|
| Steer | spins the steer motors in place, drive coasting (7 V step) | **steer** gains → `TunerConstants.steerGains` |
| Rotation | spins the robot in place (π rad/s step) | heading gains, and kA per module for the MOI calculator |
| Translation (off) | drives all modules forward/back (4 V step) | voltage drive gains, which this drive doesn't use |

**The drive isn't tuned with SysId.** It closes its loop in `TorqueCurrentFOC`, and SysId only fits
voltage control. Tune its kS and kP by hand instead ([Drive gains](#drive-gains-torquecurrentfoc)).
The Translation OpModes are commented out in `SysIdOpModes`; uncomment them only if the drive goes
back to `ClosedLoopOutputType.Voltage`.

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
   - **Steer**: one steer motor's Position / Velocity / MotorVoltage. CTRE steer gains act on
     **azimuth rotations (after the gear ratio)**.
   - **Rotation**: `rotational_rate` takes the voltage role (it's the requested rad/s).
   - **Translation** (only if re-enabled for a Voltage drive): one drive motor's Position,
     Velocity, MotorVoltage. CTRE drive gains act on **rotor rotations (before the gear ratio)**.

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
private static final SlotConfigs steerGains =
    new SlotConfigs().withKP(<kP>).withKD(<kD>).withKS(<kS>).withKV(<kV>) /* ... */;
```

- **Steer**: the PID matters most. Raise kP until modules snap to angle without buzzing, add kD to
  stop overshoot. kS/kV help but are often optional. Steer uses `ClosedLoopOutputType.Voltage`, so
  SysId's voltage gains apply directly.

### Drive gains (TorqueCurrentFOC)

The drive's closed loop (auto, Drive To, drive-facing) is **VelocityTorqueCurrentFOC**, so its gains
are in **amps**, not volts. CTRE's guidance (their engineer's answer in the Chief Delphi thread
"Tuning Feedforwards with CTRE FOC (TorqueCurrentFOC) and SysID", Dec 2025): for a TorqueCurrentFOC
velocity loop you only tune **kS, then kP**. kV only covers viscous friction,
which is small on swerve, so leave it at 0. Don't use SysId here; it only fits voltage control.

The drive gains are 0 until you do this, so the closed loop won't move the robot. Open-loop teleop
driving (`OpenLoopVoltage`) doesn't use them and works the whole time.

1. **kS**: the torque current just before the wheel starts to move. With the robot on blocks, use
   Phoenix Tuner X's control panel to command `TorqueCurrentFOC` on one drive motor and raise it
   slowly until the wheel just starts turning. Note the amps. Do all four and average them. On the
   floor the number is a bit higher (carpet), so treat the blocks value as a starting point.
2. **kP** (amps per rotor rot/s of error): put kS in `driveGains`, start kP small, deploy, and drive
   with Drive To or an auto on the floor. In AdvantageScope, compare `Swerve/Desired Module States`
   with `Swerve/Module States`. Raise kP until the speeds track without buzzing or oscillating.
3. Leave kA at 0 unless the robot lags when it accelerates.

```java
// TunerConstants
private static final Slot0Configs driveGains =
    new Slot0Configs().withKP(<kP>).withKI(0).withKD(0).withKS(<kS>).withKV(0);
```

!!! warning "Unverified on SystemCore"
    Commanding a motor from Tuner X needs the device to accept Tuner X control. On a roboRIO,
    FRC-locked devices only run while the robot is enabled. Check CTRE's Tuner X docs for how this
    works with SystemCore before relying on step 1.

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
