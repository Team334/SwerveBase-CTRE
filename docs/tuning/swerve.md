# Tuning swerve

Work through these steps in order.

1. Phoenix Tuner X swerve generator → `TunerConstants` (IDs, offsets, inversions, ratios)
2. Wheel radius characterization
3. Steer SysId → [manual drive tuning with TorqueCurrentFOC](#drive-gains-torquecurrentfoc) → rotation SysId. Leave Translation SysId off for this drive unless using `ClosedOutputLoop.Voltage`.
4. Chassis MOI and max velocity/torque (for Choreo)
5. Slip current and pose PID (autos)

Read [Tuning mechanisms](mechanisms.md) first for what the gains mean and how to read SysId results.

## 1. Phoenix Tuner X swerve generator

[CTRE’s Tuner X swerve project generator](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/index.html)

1. **Create the project.** Enter the wheel radius in inches (a measured guess is fine until step 2), front-left to front-right and front-left to back-left distances (inches), and module type (or Custom with drive/steer ratios).
2. **Configure modules.** Pick each module's CANcoder, steer motor and drive motor.
3. **[Validate and calibrate](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/validating-drivetrain.html) in the order Tuner X prompts.** Keep the battery above 11 V. In *Verify Steer*, modules should turn counterclockwise seen from above. Run *Verify Drive* to check drive inversions. For encoder calibration, line up all modules with the **bevel gears facing the robot’s centerline**, then calibrate the CANcoder offsets. Check the resulting headings.
4. **Generate only TunerConstants.**

This project’s `TunerConstants` is customized. `createDrivetrain()` returns our `Swerve`, the generated drivetrain class is `TunerSwerveDrivetrain`, and Phoenix 26.70 uses `withNetwork(kCANBus)`. **Don’t replace the whole file.** Copy the new CAN IDs, encoder offsets, inversions, gear ratios and module locations into the existing one.

Also set `kSlipCurrent` (project default 120 A) and `kSpeedAt12Volts`. Use theoretical free velocity as an initial estimate for the latter. Phoenix uses it to estimate open-loop voltage. It does not set the robot’s maximum closed-loop velocity.

## 2. Wheel radius characterization

The wheel radius sets how far the robot thinks it drove, so it affects odometry and autos. It changes as treads wear or are swapped, so redo it after replacing tread.

The robot spins slowly in place. The gyro measures how far the robot turned and the drive encoders measure how far the wheels rolled. Use the same angular units for both.

`wheelRadius = gyroRotation × driveBaseRadius / wheelRotation`

1. Put the robot **on carpet** with room to spin. Hard floors can give different results.
2. Select the **Wheel Radius Characterization** utility OpMode and **Enable**. The modules point tangentially, wait 1.5 s, then the robot rotates slowly.
3. Let it turn **at least five to ten full rotation**, then **Disable**.
4. Find the `Wheel Radius Inches: <value>` info alert in AdvantageScope’s alerts or the console.
5. Put it in `TunerConstants.kWheelRadius`.

If this utility uses `DriveRequestType.Velocity` and the drive gains are still zero, run it with an open-loop drive request for the first measurement. Recheck the radius after tuning.

## 3. SysId and manual drive tuning

Use SysId for steer and rotation. Tune the drive with a separate velocity test. Each SysId routine has four utility OpModes in the **Swerve SysId** group in `SysIdOpModes`, one per test. Run `<Routine> Forward Quasistatic`, `Reverse Quasistatic`, `Forward Dynamic` and `Reverse Dynamic`.

| Routine | What it moves | Gives |
|---|---|---|
| Steer | Spins the steer motors in place, drive coasting (7 V step) | Voltage steer gains for `TunerConstants.steerGains` |
| Rotation | Spins the robot in place (π rad/s step) | Heading analysis, or angular kA for the MOI calculator with different input signals |
| Translation (off) | Drives all modules forward/back (4 V step) | Voltage drive gains, unused by this project |

Leave the Translation OpModes commented out in `SysIdOpModes` unless the drive goes back to `ClosedLoopOutputType.Voltage`. **Do not substitute `TorqueCurrent` for SysId’s voltage channel to tune the drive.** Use [Drive gains (TorqueCurrentFOC)](#drive-gains-torquecurrentfoc). Comment out unused routines to keep the DS list short.

### Running

- **Space.** If you switch to voltage drive, translation needs at least 10 ft, ideally 20 ft, of open floor in the direction it drives. It can’t be characterized on blocks.
- Run a routine’s four OpModes one after another. Select one, Enable, let it finish (or Disable early if it runs out of room), then run the next. If a test runs out of room or hits something, lower the timeout (`SysIdRoutine.Config` in `Swerve`) and re-run in a clear lane.
- Use one routine per log. `SignalLogger` starts with the robot, so run all four tests of a routine without restarting, then power-cycle or restart robot code before the next routine to start a new `.hoot` file.

### Getting the data into SysId

1. In **Tuner X → Log Extractor**, download the `.hoot` and convert it to **WPILOG** using [CTRE Log Extractor](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tools/log-extractor.html).
2. In the **SysId tool**, open the `.wpilog`. Set **Test State** to the `state` string entry.
3. Select signals from the same test.

   - **Steer.** Use one steer motor’s Position, Velocity and MotorVoltage. CTRE steer gains act on **azimuth rotations (after the gear ratio)**.
   - **Rotation for heading.** Use the requested `rotational_rate` (rad/s) as the input in the voltage field, Pigeon yaw for position and `AngularVelocityZWorld` for velocity. Convert degrees and degrees/s to radians and radians/s by multiplying by π/180 if needed. Keep continuous yaw through full turns.
   - **Rotation for MOI.** Keep the same gyro signals. Use one drive motor’s `MotorVoltage` as input and repeat for each motor. [CTRE documents the two rotation analyses here](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/swerve/SwerveRequest.SysIdSwerveRotation.html).
   - **Translation only if re-enabled for a voltage drive.** Use one drive motor’s Position, Velocity and MotorVoltage. CTRE drive gains act on **rotor rotations (before the gear ratio)**.

4. Select **Simple Motor**, load and check the diagnostics.

### Reading the results

- Check the motor, test state and units before trusting the numbers.
- **R².** Values close to 1 are better. Above 0.9 is a useful initial check. Review the plot and sample count too.
- **Voltage tests.** On the quasistatic plot, voltage vs velocity should be close to a straight line. The slope is `kV`. Check the magnitude against `12 V / free velocity` in the correct units. This check does not apply to a torque-current loop.
- **Distorted results.** If the plot curves or gains are huge or negative, check signs, signals, units, clipping, slip and test duration. Correct the cause and re-run before applying gains.

### Where the steer gains go

Update `steerGains` in `TunerConstants`. Use the existing chain’s `withKP`, `withKD`, `withKS` and `withKV` calls. Keep these values separate from `driveGains`.

Steer uses `ClosedLoopOutputType.Voltage`. Match SysId’s units to azimuth rotations. Raise `kP` until modules snap to angle without buzzing, then add `kD` to reduce overshoot. The effect of `kS` and `kV` depends on the steer request and its velocity reference.

### Drive gains (TorqueCurrentFOC)

**Tune the drive motors by hand. Find `kS` first, then tune `kP` on carpet.** Leave Translation SysId off. Its voltage gains have the wrong units for this loop. Keep the steer motors on `Voltage` and tune them separately.

[CTRE’s swerve advice on Chief Delphi, post 2](https://www.chiefdelphi.com/t/tuning-feedforwards-with-ctre-foc-torquecurrentfoc-and-sysid/509435/2) gives the order. The low-velocity check below adapts [CTRE’s manual tuning guide](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/manual-pid-tuning.html) to a drivetrain. **The velocities, current steps, repeat counts and acceptance criteria below are examples for our team.** Measure the gains on the robot.

#### 1. Check which request is running

In `TunerConstants`, check the **existing** module factory chain. These lines select the drive gains and their output units.

```java
.withDriveMotorGains(driveGains)
.withDriveMotorClosedLoopOutput(
    SwerveModuleConstants.ClosedLoopOutputType.TorqueCurrentFOC)
```

Then check the request sent to `setControl()`. Changing the factory alone leaves open-loop teleop unchanged.

| Request | What it does | When to use it |
|---|---|---|
| `DriveRequestType.OpenLoopVoltage` | Commands voltage directly and bypasses `driveGains` | Normal open-loop teleop |
| `TorqueCurrentFOC` on one Talon FX | Commands motor torque current in amps with no velocity target | Optional friction test on blocks |
| `DriveRequestType.Velocity` with the factory above | Runs `VelocityTorqueCurrentFOC` on each drive Talon FX | Carpet test, then verify auto, Drive To and drive-facing |

Check `IsProLicensed` on **all four** drive Talons. A required FOC request on an unlicensed controller disables its output and sets `UnlicensedFeatureInUse`. Turning on `EnableFOC` in a voltage request still leaves its output in volts. [CTRE control modes and licensing](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/talonfx-control-intro.html)

#### 2. Find a starting kS on blocks

`kS` is the torque current that nearly overcomes friction. Measure the last step where the wheel **stays still**. A wheel that has already started rolling can keep moving at a lower current.

1. Disable. Secure the chassis on stands with all wheels clear. Keep people clear of the wheels and have someone ready to disable at the Driver Station. Select an idle test mode so normal drive code cannot take over. Keep current limits enabled.
2. In **Tuner X → Device List**, select the front-left **drive** Talon by CAN bus and ID. In **Signal & Control**, plot `TorqueCurrent` (A), `RotorVelocity` (rot/s) and `Position` (rot). Use the signed torque current for this test. `SupplyCurrent` measures battery draw.
3. Select **TorqueCurrentFOC** with output **0 A**. Pick a low test ceiling, for example **5 A**. Set `MaxAbsDutyCycle` low, for example `0.10`, to limit unloaded velocity. If you cannot set a cap, skip to the carpet test. Check the request’s `Deadband` and the device’s `TorqueNeutralDeadband`. A command inside the deadband tells you nothing about friction.
4. Enable Tuner control at zero and enable the Driver Station. From rest, increase the current in **0.25 A** steps, pausing about **0.5 s** per step. If you reach the test ceiling without movement, disable and investigate. Confirm measured current follows the command. At the first sustained motion, return to zero and disable immediately. Check the recorded position trace for continued rotation in one direction. Ignore a single noisy velocity sample.
5. Read the last stationary step in the plot. If 1.50 A held still and 1.75 A moved, record **1.50 A**. Wait for a full stop and repeat with negative current. Collect three trials in each direction for each corner (FL, FR, BL, BR). Disable before switching devices.
6. For each corner, take the median of the three current magnitudes in each direction. Compare the eight results. Investigate any large outlier for rubbing, gear mesh or a bad bearing. For one shared `driveGains`, start with the lowest repeatable magnitude across the healthy modules. Averaging signed forward and reverse readings would cancel them.

**Systemcore.** [Tuner X added Systemcore support in 2026.10.0.0](https://api.ctr-electronics.com/changelog.html) and [FRC control requires Driver Station enable](https://v6.docs.ctr-electronics.com/en/stable/docs/tuner/controlling-devices.html). If the control is unavailable, you cannot limit unloaded velocity, or current does not follow the request, disable both controls. Check the bus, mode, license and faults. If direct control or its duty cap is unavailable and the robot’s own velocity control works, skip the blocks test and start the carpet test with `kS = 0`.

[Raw current request and duty cap](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/controls/TorqueCurrentFOC.html) · [Tuner X plotter](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/plotting.html)

#### 3. Set a small kP and run a straight-line test

With only `kS` and `kP` active and no external feedforward, [the Talon’s velocity loop](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/controls/VelocityTorqueCurrentFOC.html) works like this.

```text
error = target rotor rot/s − measured rotor rot/s
requested amps = kS × sign(target rotor rot/s) + kP × error
```

At `kP = 0` there is no velocity correction. If `kS` exceeds running friction, the wheel can keep accelerating past the target. **Use a small positive kP before commanding velocity**, even while refining `kS`. [Chief Delphi explanation, post 7](https://www.chiefdelphi.com/t/tuning-torquefoc-drive-on-ctre-swerve-using-velocity-gains/507900/7)

**Pick an initial kP from the current you want the P term to add.** For straight travel with the wheels aligned, use the measured wheel radius in meters and the drive reduction in motor turns per wheel turn.

```text
rotor rot/s = module velocity (m/s) × reduction / (2π × radius in m)
starting kP = desired P current (A) / initial velocity error (rot/s)
```

For example, a 0.50 m/s step from rest with a 6.75 reduction and a 0.0508 m radius gives 10.57 rotor rot/s of error. To add about 5 A per motor, `kP = 5 / 10.57 ≈ 0.47` A/(rot/s). With `kS = 1.50` A and the rounded `kP = 0.47`, that asks for about 6.47 A initially, before limits. Phoenix does the conversion when driving. Pass **0.50 m/s** to `RobotCentric`.

```java
// TunerConstants — example only. Replace both values with our own.
private static final Slot0Configs driveGains = new Slot0Configs()
    .withKS(1.50).withKP(0.47)
    .withKI(0).withKD(0).withKV(0).withKA(0);
```

Add a temporary utility OpMode for this test. The snippet below supplies the request and stop methods for `Swerve`. The OpMode supplies the timer and hold-to-run button. **Leave Tuner X motor control disabled.** Bypass the joystick, heading hold, path follower, pose PID and Choreo force inputs. Start with straight, aligned modules and a clear carpet lane with room to stop in both directions. Run one direction per enable.

```java
// Example inside Swerve. Call from the test OpMode every cycle.
// Start elapsedSec at 0 once per run. Pass a fixed signed velocity in m/s.
private final SwerveRequest.RobotCentric driveTest =
    new SwerveRequest.RobotCentric()
        .withDriveRequestType(SwerveModule.DriveRequestType.Velocity)
        .withVelocityY(0.0)
        .withRotationalRate(0.0);

public void runDriveTest(double elapsedSec, double velocityMps, boolean held) {
    boolean active = held && elapsedSec >= 0.25 && elapsedSec < 1.75;
    setControl(driveTest.withVelocityX(active ? velocityMps : 0.0));
}

public void stopDriveTest() {
    setControl(driveTest.withVelocityX(0.0));
}
```

Call `stopDriveTest()` on release, timeout, cancellation and OpMode exit. End the test on release so pressing again cannot restart it mid-run. Disable immediately if the robot veers, vibrates or runs short of space. For each gain change, disable, update `TunerConstants`, redeploy and verify Slot 0 on each drive Talon after startup.

[Phoenix drive gain units](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/swerve/SwerveModuleConstantsFactory.html) · [Drive request types](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/swerve/SwerveModule.DriveRequestType.html) · [RobotCentric](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/swerve/SwerveRequest.RobotCentric.html)

#### 4. Refine kS on carpet, then raise kP

In AdvantageScope, overlay `Swerve/Desired Module States` and `Swerve/Module States`. Compare the **signed velocity in m/s for the same corner** and check its steer angle. Swerve can flip a wheel’s velocity sign and turn its target angle 180° for the same motion. Use that module’s target as the reference.

In Tuner X or the `.hoot` log, check the same drive motor’s [Talon signals](https://api.ctr-electronics.com/phoenix6/latest/java/com/ctre/phoenix6/hardware/traits/HasTalonSignals.html). If a trace has just one or two updates during the step, check the signal update rate. Capture enough samples to see the rise and settling before changing gains.

| Signal | What to look for |
|---|---|
| `ControlMode` | `VelocityTorqueCurrentFOC` during the step |
| `ClosedLoopReference` and `Velocity` | Target and measured drive velocity in rotor rot/s for this configuration |
| `ClosedLoopError` and `ClosedLoopProportionalOutput` | Error and the current correction from `kP`. At 2 rot/s error, `kP = 0.47` contributes 0.94 A. |
| `TorqueCurrent`, `DutyCycle` and `SupplyVoltage` | Current clipping, duty cycle near ±1 or battery sag during acceleration |

1. **Hold kP fixed.** Run +0.50 m/s, stop fully, then run −0.50 m/s. Inspect the **last 0.5 s before the stop command** (1.25–1.75 s in the example). Only use a flat part of the trace. If velocity is still changing, try a smaller step. If it never starts, check the active request, measured current and limits before raising `kS`.
2. **Adjust kS using velocity magnitudes.** If the targets are ±0.50 m/s and the settled velocities are +0.46 and −0.46, increase `kS` by 0.10–0.25 A. If they settle at +0.54 and −0.54, decrease it. Repeat until the bias is small in both directions. A problem on one corner or in only one direction calls for a mechanical and alignment check first. If a wheel lunges on a tiny request, back off `kS` and retest.
3. **Freeze kS.** Repeat the same step. If the response is slow and current has room to rise, increase `kP` by about 25% per run. For example, `0.47` becomes `0.59`, then `0.74` rounded. Compare the time to reach 90% of target and how often velocity crosses the target afterward. If velocity repeatedly rises above and falls below the target, disable and return to the last stable value. Use smaller changes near that point.
4. **Verify at a second velocity.** Try ±1.0 m/s, then higher velocities only as space permits. An example pass criterion is three repeatable runs per direction, with all four modules within 0.05 m/s of their targets for the final 0.5 s, no sustained oscillation and a clean stop. Recheck after setting the final slip current.
5. **Save the gains.** Commit `driveGains` in `TunerConstants`. Record the wheel radius, reduction, current limits and log name. Restore the normal requests, confirm auto uses `Velocity`, then tune pose PID.

#### 5. If the graph looks wrong

| Symptom | Check first |
|---|---|
| Changing `kP` does nothing | Verify the active request, `ControlMode`, Slot 0 readback and nonzero reference. Normal open-loop teleop bypasses the gains. |
| Current stays flat at a limit while velocity lags | Check [stator, supply and peak torque limits](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html). Try a smaller velocity step. More `kP` cannot create extra current at the limit. |
| Wheels twitch with the sticks centered | Zoom in on the velocity reference. A facing-angle request can keep asking for tiny corrections. Check rotational deadband and heading hold before changing `kS`. [Chief Delphi, posts 11–14](https://www.chiefdelphi.com/t/ks-with-torquefoc-control-and-ctre-drive-train/514219/11) |
| Straight steps track but auto lags during acceleration | Leave drive-slot `kA = 0`. Check that the auto actually passes X/Y wheel forces in newtons, in the [request’s coordinate frame and module order](https://api.ctr-electronics.com/phoenix6/latest/java/src-html/com/ctre/phoenix6/swerve/SwerveRequest.html). Check for slip and current limiting. [CTRE explanation, post 23](https://www.chiefdelphi.com/t/tuning-torquefoc-drive-on-ctre-swerve-using-velocity-gains/507900/23) |
| Measured module velocities match targets but the robot misses the path | Check wheel radius, slipping, gyro heading and pose error before increasing drive `kP`. |

**Why leave kV at zero?** The Talon’s current controller already compensates for the motor’s back EMF. Here `kV` would mainly cover velocity-dependent drag, which is usually small on swerve. The `12 V / free velocity` sanity check belongs to voltage control. The angular `kA` used in the chassis MOI calculator is a separate measurement and never goes in `driveGains`.

## 4. Chassis MOI and Choreo limits

Choreo needs the robot’s moment of inertia (MOI) and motor limits to plan realistic paths.

**MOI**

1. From the **Rotation** SysId log, get angular `kA` (volts per rad/s² of chassis rotation) for **each drive motor**, in the order front-left, front-right, back-left, back-right. Use the [motor-voltage input described in section 3](#getting-the-data-into-sysid). Check the gyro scale and whether each motor’s voltage sign agrees with the positive yaw convention before trusting the fits. These values belong to the MOI calculation only.
2. Enter them in the tunable `Calculator/Angular kA Per Module` (AdvantageScope tuning mode).
3. Run the **Calculate Chassis MOI** utility OpMode. An info alert shows `Chassis MOI: <value>` (kg·m²).
4. Put it in `SwerveConstants.moi` and in Choreo’s robot config.

**Max velocity and torque.** Run **Calculate Motor Max Velocity/Torque**. It reports max motor velocity (rpm) and torque from the current limits, scaled by `Calculator/Headroom` (default 0.8 so pose correction has room). Put those in Choreo’s robot config. Recalculate if you change the current limits.

## 5. Slip current and autos

- **Slip current** (`TunerConstants.kSlipCurrent`, front slip current in `SwerveConstants`) is the stator current where wheels start slipping. Follow [CTRE’s slip test](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html). On carpet, with the chassis against a suitable fixed barrier and everyone clear, slowly raise output and watch current when wheel velocity jumps while the robot stays still. Stop immediately at slip. This value limits available drive torque and is separate from `kS`.
- **Pose PID** sets how hard autos correct toward the path. First confirm that the auto sends `DriveRequestType.Velocity` and that measured module velocities follow their targets. Use tunables `Tuning/Pose Translation kP/kD` and `Tuning/Pose Rotation kP/kD`, all 0 to start. Run an auto, raise `kP` until the robot tracks the path without wobbling, add a little `kD` if it oscillates, then copy the values into `SwerveConstants`.

## 6. Swapping to a Pigeon 3.0

The 2026-compatible Pigeon 3.0 firmware runs on the `Pigeon2` API with [Phoenix 6 26.3.1 or newer](https://api.ctr-electronics.com/changelog.html). Keep `withPigeon2Id` in `TunerConstants` and only change `kPigeonId` if the new one isn’t on that ID. With the 26.3.1 API, Tuner X can’t edit Pigeon 3 configs, plot it, or run its Self Test. Mount calibration does work. If a firmware update fails with `InvalidCrfFileSzInvalid`, check whether the Phoenix version doing the update is older than 26.3.1. Flash it from a compatible Tuner X on a laptop over a CANivore instead.

After the swap, run these checks.

1. Flash the latest compatible Pigeon 3 firmware and run **mount calibration** in Tuner X.
2. **Direction.** Turn the robot counterclockwise by hand. `Swerve/Raw Heading` must go **up** (CCW+). If it goes down, check the mount calibration and heading sign.
3. **Drift and scale.** Record the initial `Swerve/Onboard IMU/Pigeon Turned Since Boot (deg)` reading. Spin the robot 10 full turns by hand in the same direction and stop where it started. The absolute change should be close to 3600°. `Drift vs Pigeon (deg)` shows how far the Systemcore IMU disagrees.
4. Re-run [Wheel Radius Characterization](#2-wheel-radius-characterization). It uses the gyro, so the radius should match what you had with the old Pigeon under the same conditions. If it doesn’t, check the gyro scale, tread and test surface.
