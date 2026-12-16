# Tuning mechanisms

How to find feedforward and PID gains for a mechanism (roller, flywheel, elevator, arm) with SysId,
then finish by hand. Swerve has its own guide: [Tuning swerve](swerve.md).

## The gains

| Gain | Units (CTRE, mechanism rotations) | What it does |
|---|---|---|
| kS | volts | voltage to just overcome friction and start moving (sign of the velocity) |
| kV | volts per rot/s | voltage per unit of speed; most of the output at steady speed |
| kA | volts per rot/s² | voltage per unit of acceleration |
| kG | volts | voltage to hold against gravity (elevator: constant; arm: times cos(angle)) |
| kP | volts per rotation of error | push back toward the target |
| kD | volts per rot/s of error | damp overshoot and oscillation |

The model SysId fits ([WPILib SysId intro](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/system-identification/introduction.html)):

- simple (roller, flywheel, drive): `V = kS·sgn(v) + kV·v + kA·a`
- elevator: `V = kG + kS·sgn(v) + kV·v + kA·a`
- arm: `V = kG·cos(θ) + kS·sgn(v) + kV·v + kA·a`, with θ measured from horizontal

## Which gains each mechanism needs

| Mechanism | Usually needs | Notes |
|---|---|---|
| roller / intake wheels / indexer | kS, kV, (kP) | often velocity or just voltage control |
| flywheel / shooter | kS, kV, kP, (kA) | kA is small; R2025's flywheels logged it but didn't use it |
| elevator | kS, kG, kV, kA, kP, (kD) | needs drum radius, gear ratio, stage count |
| arm / wrist / intake pivot | kS, kG, kV, kA, kP, (kD) | needs gear ratio, angle zero at horizontal |

R2025 used kG for its intake pivot too (`IntakeConstants.actuatorkG = 0.2127 V`), so a pivoting
intake is an arm: include kG.

## Units and conversions

Use CTRE's `SensorToMechanismRatio` so the motor reports **mechanism** rotations, and then all gains
are in mechanism units. R2025's wristevator does this:

```java
leftMotorConfigs.Feedback.SensorToMechanismRatio = elevatorGearRatio;  // 9
wristMotorConfigs.Feedback.SensorToMechanismRatio = wristGearRatio;    // 33.75
```

`SensorToMechanismRatio` is "sensor rotations to the mechanism's output, greater than 1 is a
reduction"; `RotorToSensorRatio` is for a fused CANcoder (rotor to CANcoder)
([CTRE FeedbackConfigs](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/closed-loop-requests.html)).

### Elevator

- **Drum circumference** = 2π × drum radius. One drum rotation moves the first stage one
  circumference. R2025: `drumRadius = 1.504 in / 2`, `elevatorGearRatio = 9`.
- R2025 tracks elevator "height" as **drum rotations** (an angle) and converts only where meters are
  needed: `meters = drumRotations × drumCircumference`.
- **Cascade (continuous) rigging**: the carriage moves N times the first stage, where N is the
  number of stages it rides on. So carriage meters = drum rotations × circumference × N. Fold N
  into your conversion; CTRE and WPILib's `ElevatorSim` have no stage parameter
  ([cascade worked example](https://learnfrc.com/guides/mechanical-build/worked-examples-mini-projects/cascade-elevator)).
  TODO: confirm R2025's exact rigging before reusing its numbers.
- CTRE gravity type: `GravityTypeValue.Elevator_Static` (kG always applied with the same sign).

### Arm / wrist

- CTRE gravity type: `GravityTypeValue.Arm_Cosine`. The sensor must read **0 when the arm is
  horizontal** and be 1:1 with the arm (use `SensorToMechanismRatio` and an offset), or kG is
  applied at the wrong angle. `GravityArmPositionOffset` fixes a center of mass that isn't on the
  arm's centerline.
- kG is the voltage to hold the arm **horizontal**; it depends on the arm's mass and how far its
  center of mass is from the pivot. A longer arm or heavier game piece needs more.
- For WPILib's `ArmFeedforward` (`org.wpilib.math.controller`), the angle is in radians from
  horizontal.

### WPILib feedforward classes (2027)

All in `org.wpilib.math.controller`, gains as plain `double`s:

```java
new SimpleMotorFeedforward(kS, kV, kA);
new ElevatorFeedforward(kS, kG, kV, kA);   // kG comes before kV
new ArmFeedforward(kS, kG, kV, kA);        // calculate(angleRadsFromHorizontal, velocity)
```

With CTRE you usually don't need these: put the gains in the motor's `Slot0Configs` and the motor
runs the feedforward and PID itself.

## Step 1: write the SysId routine

```java
private final SysIdRoutine _routine =
    new SysIdRoutine(
        new SysIdRoutine.Config(
            null,              // ramp rate, default 1 V/s
            Volts.of(4),       // dynamic step voltage (default 7 V; lower for short travel)
            Seconds.of(5),     // timeout; shorten if the mechanism runs out of travel
            state -> SignalLogger.writeString("state", state.toString())),
        new SysIdRoutine.SysIdMechanism(
            volts -> _motor.setControl(_voltageRequest.withOutput(volts)), null, this));

public Command sysId(SysId.Test test) {
  return SysId.test("Elevator", _routine, test);   // one of the 4 tests
}
```

Then add four `@Utility` OpModes, one per test (copy a block from `SysIdOpModes`), e.g.
`super(r.elevator().sysId(Test.FORWARD_QUASISTATIC))`. Comment out the blocks you aren't using.

- The four tests: **forward quasistatic, reverse quasistatic, forward dynamic, reverse dynamic**.
  Quasistatic is a slow voltage ramp, dynamic is a voltage step.
- For limited travel, `SysId.test(name, routine, test, stopForward, stopReverse)` ends the forward
  tests when `stopForward` is true and the reverse tests when `stopReverse` is true.
- **Mechanisms with limited travel** (elevators, arms): the routine only outputs voltage; it will
  drive into hard stops. Keep soft limits on, start the mechanism near the middle, and shorten the
  timeout / step voltage so each test ends before the end of travel. One Chief Delphi approach:
  start at 7 V step with 1 V/s ramp and raise only if needed
  ([CD thread](https://www.chiefdelphi.com/t/how-to-run-sysid-on-mechanisms-with-limited-range-of-motion/509406)).
- For an elevator, run "forward" as up and "reverse" as down; for an arm, avoid passing straight up
  (gravity flips sign).
- Never use 100% output for SysId; it corrupts the data.

## Step 2: run it and get the log

1. Deploy. For each of the four OpModes: select it, **Enable**, let it finish (or **Disable** before
   the end of travel), then select the next. Stand clear; disable if anything goes wrong.
2. `SignalLogger.start()` runs from robot startup, so CTRE writes a `.hoot` log with the motor
   signals and the `state` string. All four tests must be in **one** log, so run them without
   restarting robot code; if you re-run, restart code to start a new log.
3. In **Phoenix Tuner X → Log Extractor**, download the `.hoot` and **Convert** it to **WPILOG**
   ([CTRE Log Extractor](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tools/log-extractor.html)).
   Don't use third-party converters. Logs from devices without Phoenix Pro export a limited signal
   set; use **Deep Scan** if Pro signals are missing.

On SystemCore, CTRE's `SignalLogger` writes `.hoot` files to a `logs` folder on the first USB flash
drive it finds, or to `/home/systemcore/logs` if there's none (Phoenix 26.70 `SignalLogger`
javadoc). WPILib's `DataLogManager` uses the same rule for `.wpilog` files (alpha-8 javadoc). A USB
drive is the easy way to carry logs off the robot.

## Step 3: load it in SysId

([WPILib: loading data](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/system-identification/loading-data.html))

1. Open the SysId tool (**WPILib: Start Tool → SysId**), open the `.wpilog`.
2. Drag the **state** string entry to **Test State**.
3. Drag the motor's **Position**, **Velocity** and **Voltage** (CTRE: `MotorVoltage`) entries into
   their slots. **Pick the motor you actually measured**, and set **Units** to match (rotations if
   you used `SensorToMechanismRatio`).
4. Pick the analysis type: **Simple Motor**, **Elevator** or **Arm**. Load.

## Step 4: read the results

([WPILib: diagnostics](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/system-identification/viewing-diagnostics.html))

- **Sim velocity R²**: how well the model matches. "North of 0.9 indicates a good fit." Closer to 1
  is better, but it means more with more samples.
- **Acceleration R²** is noisy and "rarely goes above 0.5"; below ~0.2, kA is dubious (often fine
  to leave kA at 0 for light mechanisms).
- **Read the slope**: the quasistatic voltage-vs-velocity plot should be nearly a straight line;
  its slope is **kV** and where it crosses 0 velocity is about **kS**. A dynamic test should look
  like an exponential rise to a steady speed.
- **Sanity check kV**: kV should be close to `12 V / free speed` in the same units (free speed at
  the mechanism, after the gear ratio). Way off usually means wrong units or entries.
- **Distorted results** (curvy plots, negative kS, tiny R²): the mechanism probably hit a limit,
  slipped, or the wrong entries were selected. Shorten the test (timeout / step voltage), make sure
  you selected the measured values, and re-run into a fresh log. Negative kS happens a lot with CTRE
  data; if everything else looks right, try a small positive kS.
- A long flat tail at the start of the quasistatic plot means the velocity threshold is too low;
  a big gap in the acceleration plot means it's too high.

## Step 5: put the gains in and finish by hand

```java
var slot = new Slot0Configs();
slot.kS = 0.057; slot.kG = 0.322;   // R2025 elevator values, V
slot.kV = 1.1185;                   // V per (drum rot/s)
slot.kA = 0.0267;                   // V per (drum rot/s²)
slot.kP = 6.74;                     // V per drum rot of error
slot.GravityType = GravityTypeValue.Elevator_Static;
```

1. Start with SysId's kS/kV/kA/kG and **kP = 0**. With only feedforward, a velocity-controlled
   mechanism should already get close to the target speed.
2. Raise **kP** until it reaches the target quickly without oscillating; if it overshoots, back off
   or add a little **kD**. SysId's suggested feedback gains are a starting point; R2025 ended up
   lower than SysId suggested (elevator kP 6.74 vs "15 from SysId", wrist 13.08 vs 17.2).
3. For position moves, use **Motion Magic**: set `MotionMagicCruiseVelocity` (rot/s),
   `MotionMagicAcceleration` (rot/s²) and optionally `MotionMagicJerk` (0 = trapezoid,
   >0 = S-curve) ([CTRE Motion Magic](https://v6.docs.ctr-electronics.com/en/latest/docs/api-reference/device-specific/talonfx/motion-magic.html)).
   Start slow, then raise.
4. Make the gains `DogLog.tunable(...)` fields while tuning so you can change them live in
   AdvantageScope's tuning mode, then copy the final numbers into `Constants`.

### Shortcut without SysId

For kG and kS you can do a static test: slowly raise voltage until the mechanism just starts
moving up (kG + kS) and just starts moving down (kG − kS); half the sum is kG, half the difference
is kS. Useful for an elevator that can't run the reverse tests.
