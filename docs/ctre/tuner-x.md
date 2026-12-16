# Phoenix Tuner X

Phoenix Tuner X is CTRE's desktop app for its devices. In CTRE's words, it's "the companion
application allowing you to update, configure, analyze, and control your devices." You use it to
set CAN IDs, update firmware, check faults, activate Phoenix Pro licenses, generate the swerve
constants and convert `.hoot` logs.

This page covers what Tuner X is for and how it fits this repo. For screens and buttons, follow the
links to [CTRE's Tuner X docs](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/index.html);
the UI changes between releases, and this page doesn't try to copy it.

!!! warning "2027 status"
    This page was checked in December 2026 against CTRE's website and Phoenix 6 `26.70.0-alpha-2`.
    CTRE's Tuner X pages still describe the 2026 release on the roboRIO, with no 2027 or
    SystemCore page yet. Anything below that depends on the robot controller is marked
    **Unverified**.

## Connecting

Tuner X talks to a **Phoenix Diagnostics Server**, which CTRE describes as "installed onto the
robot controller (either manually or via a robot program)." The server passes Tuner X's requests
to the devices on the CAN buses.

CTRE's connection page lists these presets, plus a box to type an IP address:

| Preset | What CTRE says it does |
|---|---|
| Driver Station | "Retrieves the robot IP from the FRC Driver Station if launched" |
| roboRIO USB | "Defaults to `172.22.11.2` which is the roboRIO IP when connected via USB" |
| localhost | "Use for simulation or hardware-attached CANivore" |

CTRE lists **localhost** for simulation. Try it with this repo's simulator running; if Tuner X
shows the simulated swerve devices, it's a safe way to learn the app without a robot.

!!! warning "Unverified: connecting to SystemCore"
    Every address on CTRE's page is a roboRIO address. Not yet confirmed for SystemCore:

    - which preset or IP address to use
    - whether USB works
    - whether robot code must be running for Tuner X to see devices

    Try the Driver Station preset with the DS connected first, with this repo's code deployed so
    Phoenix 6 is running. Then check CTRE's site for a 2027 version of
    [Connecting Tuner](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/connecting.html).

## Device list

The **Devices** page shows one card per device, with its model, ID, CAN bus and firmware. Card
color tells you about firmware: green means "Device has latest firmware," and yellow means "A new
firmware version is available." See
[Device List](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/device-list.html).

The first thing to check on a new or rebuilt robot: all 13 swerve devices appear on the `swerve`
bus, with the IDs `TunerConstants` expects:

| Module | Drive TalonFX | Steer TalonFX | CANcoder |
|---|---|---|---|
| Front left | 1 | 2 | 1 |
| Front right | 3 | 4 | 2 |
| Back left | 5 | 6 | 3 |
| Back right | 7 | 8 | 4 |

The Pigeon is ID 1 (`kPigeonId`). IDs only need to be unique within a device type, which is why
TalonFX 1, CANcoder 1 and Pigeon 1 can share a bus. A device that's missing or has the wrong ID
shows up in robot code as `CTREUtil.attempt` ERROR faults at boot (see
[CTRE Phoenix 6](phoenix6.md)).

## Firmware updates

Updating a device's firmware is called a **field upgrade**. Tuner X can do one device or many at
once. From the Devices page, **Batch Field Upgrade** has a year selector for the firmware year,
**Update to latest**, and a **Custom** option for picking a version per device model. If you
cancel a batch, CTRE notes it "will **not** cancel the current device in progress," so wait for
that device to finish.

Device firmware must go with the Phoenix 6 library version in `vendordeps/`. This repo uses the
26.70 (2027) library, so pick the 2027 firmware.

!!! warning "Unverified"
    Check which exact firmware versions pair with Phoenix 6 `26.70.0-alpha-2` before updating.
    Look in CTRE's release notes or Tuner X's firmware year list. If the year selector has no
    2027 entry, ask before flashing anything.

**Pigeon 3 firmware.** If an update fails with `InvalidCrfFileSzInvalid`, the Phoenix doing the
update is older than 26.3.1. Flash it from Tuner X on a laptop over a CANivore instead (from
section 6 of [Tuning swerve](../tuning/swerve.md)).

## Configs

The **Configs** tab lets you view, modify, back up, restore and factory-default a device's configs
([Tuner Configs](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/configs.html)).

Remember that **robot code applies configs at startup**. The swerve API applies the
`TunerConstants` configs every boot and overwrites settings like inverts, neutral mode, gains and
the drive stator limit. A value you change only in Tuner X can disappear on the next boot. Use
Tuner X to experiment, then put the value in code. See [Configs](phoenix6.md#configs).

## Self Test Snapshot

Self Test Snapshot "will show the immediate state of the device." It has **Refresh**, **Clear Faults**, **Copy Self Test** and **Share to Support** buttons
([Self Test Snapshot](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/self-test.html)).
Use it when `FaultLogger` reports a hardware fault, or to confirm a device's Pro license.

## Plotting and controlling devices

Tuner X can plot a device's signals live and drive a motor directly, which makes it a quick way to
check a sensor or motor without writing code. See CTRE's
[Tuner X docs](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/index.html) for the Plot,
Controlling Devices and Multi-device Plot & Control pages.

For anything about robot *behavior*, use logs instead (`.hoot` files and DogLog, viewed in
AdvantageScope); see [Logging and debugging](../logging-and-debugging.md).

!!! danger
    Only control a motor from Tuner X with the mechanism free to move and everyone clear, exactly
    as if the robot were enabled.

## Swerve project generator

The generator "guides the user through configuring their modules, verifying their drivetrain,
encoder inverts, drivetrain inverts and more," and its output uses CTRE's swerve API
([Swerve Project Generator](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tuner-swerve/index.html)).
CTRE's steps are: requirements, create the project, configure modules, validate the drivetrain,
generate.

Our procedure, including bevel-gear direction for CANcoder calibration and validating with
*Verify Steer* and *Verify Drive*, is in section 1 of [Tuning swerve](../tuning/swerve.md). That
page says to use **Generate only TunerConstants**, not a whole new project.

### From generator output to `TunerConstants.java`

The generator writes a `TunerConstants.java` with the gains, ratios, IDs, offsets and module
positions, plus a drivetrain subclass. Ours lives at
`src/main/java/frc/robot/generated/TunerConstants.java`. Its header says it came from the **2026**
generator, and the team has customized it since. **Don't replace the file.** Generate somewhere
else, then copy the new values in.

| Copy in from a new generation | Keep as they are (repo customizations) |
|---|---|
| CAN IDs: `k<Module>DriveMotorId`, `SteerMotorId`, `EncoderId`, `kPigeonId` | `createDrivetrain()` returning our `Swerve`; the class name `TunerSwerveDrivetrain` |
| Encoder offsets: `k<Module>EncoderOffset` | `new CANBus("swerve")` and `.withNetwork(kCANBus)` (the 26.70 API) |
| Inversions: `kInvertLeftSide`, `kInvertRightSide`, `k<Module>SteerMotorInverted`, `k<Module>EncoderInverted` | `kDriveClosedLoopOutput = TorqueCurrentFOC`, with `driveGains` in amps |
| Gear ratios: `kDriveGearRatio`, `kSteerGearRatio`, `kCoupleRatio` | Tuned `steerGains`, and the Slot1 gain scheduling (`UseSlot1`, `GainSchedErrorThreshold` 0.5 degrees) |
| Module positions: `k<Module>XPos`, `YPos` | Current limits: drive supply 40 A, steer supply 25 A, `SupplyCurrentLowerTime(0)`, `kSlipCurrent` |
| `kSpeedAt12Volts` (then check it) | `kSteerFeedbackType = RemoteCANcoder`, `pigeonConfigs = null` |
| | `kWheelRadius` once it has been measured (wheel radius characterization beats the generator's guess) |

Why keep the right column? The generator doesn't know about our `Swerve` mechanism, our Pro-based
torque-current drive, or values found by tuning. Pasting a fresh file over ours would undo all of
them and could break the build.

After copying, check the change with `git diff` (see [Git basics](../git/basics.md)): only the
values you meant to change should differ. Then build, run the tests, and re-run *Verify Steer* and
*Verify Drive* on the robot.

!!! warning "Unverified"
    What a 2027 generator emits (for example, whether it already uses `withNetwork` and
    `CANBus`) hasn't been checked. If its output looks different from our file, keep our structure
    and copy only the values.

## Licensing (Phoenix Pro)

**Phoenix Pro** unlocks features such as torque-current control and FOC; see
[Phoenix Pro and FOC](phoenix6.md#phoenix-pro-and-foc) for what this repo needs it for. From CTRE's
licensing pages:

- **Activation** is done in Tuner X: "Licenses are activated by first clicking on the **LIC** icon
  in the bottom right corner of the device card." CTRE says "license activation is permanent and
  irreversible," so activate on the right device.
- **Season Pass** is "a single, cost-effective purchase that allows FRC teams to license
  compatible devices with Phoenix Pro" for the season. It contains 100 individual device licenses.
  Attaching a team number to it is permanent, and "an invalid team number on the robot will result
  in the device not appearing as Pro licensed."
- **CANivore**: "When a CANivore is licensed, all devices on that bus are **Pro** enabled without
  additional activation."
- **Checking**: run a Self Test on the device to see whether it has a valid license.

See CTRE's [Licensing](https://v6.docs.ctr-electronics.com/en/latest/docs/licensing/licensing.html)
and [Season Pass](https://v6.docs.ctr-electronics.com/en/latest/docs/licensing/team-licensing.html)
pages.

!!! warning "Unverified"
    CTRE's Season Pass text says it applies on "a roboRIO configured for the team number assigned
    to the Season Pass." How it applies on SystemCore isn't documented yet. After setting
    SystemCore's team number, run a Self Test on a swerve drive motor and confirm it shows Pro.

## Log Extractor (hoot to WPILOG)

`SignalLogger` writes `.hoot` files on the robot (see
[CTRE Phoenix 6](phoenix6.md)). Tuner X's Log Extractor can "retrieve, manage, and convert `hoot`
logs to compatible formats." Its outputs include WPILOG, the WPILib log format that SysId and
AdvantageScope read, and MCAP.

The flow used in [Tuning swerve](../tuning/swerve.md) and [Tuning mechanisms](../tuning/mechanisms.md):

1. Open **Log Extractor** in Tuner X and download the `.hoot` file from the robot.
2. Convert it to **WPILOG**. Leave the signal list empty to export everything.
3. Open the `.wpilog` in the SysId tool or AdvantageScope.

Licensing affects what you can export. CTRE says "any log that contains a pro-licensed device will
export all signals." Otherwise only a limited free set exports. Tuner X scans only the first few
megabytes of a log for Pro devices, so if a log you know has Pro devices is reported as unlicensed,
run a **Deep Scan**.

Without Tuner X (on Linux or macOS, for example), CTRE's `owlet` command-line tool converts too:

```bash
./owlet -f wpilog "input.hoot" "output.wpilog"
```

See [Log Extractor](https://v6.docs.ctr-electronics.com/en/latest/docs/tuner/tools/log-extractor.html).
`Swerve.java` has a TODO to confirm, on the first real run, that a Phoenix 26.70 hoot export loads
in the 2027 SysId app.

## Pigeon 3 limits

From section 6 of [Tuning swerve](../tuning/swerve.md):

- Tuner X **can't** edit Pigeon 3 configs, plot it, or run its Self Test until CTRE's 2027 API
  supports it.
- **Mount calibration works.** Run it after installing a Pigeon 3, then check the heading
  direction and drift as that page describes.
- Firmware updates may fail with `InvalidCrfFileSzInvalid`; see [Firmware updates](#firmware-updates).

Robot code is unaffected: the Pigeon 3 uses the `Pigeon2` class, and `FaultLogger` still checks
it. Recheck these limits whenever you update Tuner X.
