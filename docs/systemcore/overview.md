# SystemCore

**SystemCore** is the robot controller for the 2027 FRC control system. It replaces the roboRIO: it
runs our robot program, talks to motors and sensors over CAN, and connects to the Driver Station.
WPILib calls the switch "the biggest control system update since the introduction of the cRIO".

!!! warning "Pre-release hardware and software"
    Facts on this page come from the WPILib 2027 docs and API docs shipped with `2027.0.0-alpha-8`,
    and from this repo's code, checked in December 2026. SystemCore units and their OS are still
    alpha/beta. Hardware details can change before the season.

## What it is

From WPILib's [SystemCore introduction](https://docs.wpilib.org/en/latest/docs/software/systemcore-info/systemcore-introduction.html):

- It's made by Limelight, built on a Raspberry Pi Compute Module 5 with a quad-core ARM Cortex-A76
  processor, plus a Raspberry Pi RP2350 chip for reconfigurable I/O.
- It has built-in CAN, I2C, USB and Ethernet ports, and reconfigurable I/O ports for PWM, digital
  I/O and analog input. WPILib calls these Smart I/O.
- It has LEDs, a display and an **onboard IMU** (a gyro and accelerometer inside the controller).
- It runs Linux. Our program runs as a Java program on it, as it did on the roboRIO.

Limelight publishes a [technical specification PDF](https://downloads.limelightvision.io/documents/systemcore_specifications_june15_2025_alpha.pdf)
(an alpha version, dated June 2025) with the details.

!!! warning "Unverified: physical details"
    This page doesn't describe port counts, connector types, what the LEDs or display show, or the
    USB network addresses. WPILib's own pages disagree on the USB addresses (the SSH page says
    `172.26.0.1` on Windows, the network troubleshooting page says `172.28.0.1`). Check the
    Limelight spec and the current WPILib docs for your unit before relying on any of these.

## What's different for programmers

| | 2026 (roboRIO) | 2027 (SystemCore) |
|---|---|---|
| Java version | 17 (`build.gradle` on the 2026 base) | 25 (`JavaVersion.VERSION_25`) |
| Robot class | `TimedRobot` with mode methods | `OpModeRobot` with OpModes |
| CAN | one built-in bus plus CANivores | several named buses: `CANPort.CAN_S0` to `CAN_S4` |
| Built-in gyro | none | onboard IMU (`OnboardIMU`) |
| Power distribution | `new PowerDistribution()` | `new PowerDistribution(bus, id, type)` |
| Deploy target | roboRIO | `systemcore` target, files under `/home/systemcore` |
| Packages | `edu.wpi.first.*` | `org.wpilib.*` |

The code changes are covered in [What changed in WPILib 2027](wpilib-2027.md). Some roboRIO hardware
APIs were removed for SystemCore (relays, analog outputs, SPI devices and others, per the WPILib
changelog), so check the changelog before porting old mechanism code.

## How our code gets onto it

`build.gradle` declares one deploy target of type `SystemCore`:

```groovy
deploy {
    targets {
        systemcore(getTargetTypeClass('SystemCore')) {
            team = project.wpilib.getTeamNumber()
            useDefaultSystemcoreHostName()
            // ...
            wpilibStaticFileDeploy(getArtifactTypeClass('FileTreeArtifact')) {
                files = project.fileTree('src/main/deploy')
                directory = '/home/systemcore/deploy'
                deleteOldFiles = false
            }
        }
    }
}
```

- `getTeamNumber()` reads `.wpilib/wpilib_preferences.json` (team `334`).
- `useDefaultSystemcoreHostName()` adds the host name `robot.local` (checked in GradleRIO's
  `SystemCore` class).
- GradleRIO logs in as the `systemcore` user (the same login WPILib's SSH page uses), and files
  from `src/main/deploy` land in `/home/systemcore/deploy`.
- The native libraries are built for `wpi.platforms.systemcore` (see the `systemcoreDebug` and
  `systemcoreRelease` dependencies).

The commands to build and deploy are in [Set up your computer](../start/setup.md).

## CAN buses

On the roboRIO there was one built-in CAN bus. SystemCore has several, and WPILib names them with
the `org.wpilib.hardware.bus.CANPort` enum. Its javadoc says: "S0-S4 are Systemcore CAN buses.
D0-D19 are Motioncore CAN buses." Since alpha 7, every WPILib CAN device class takes a `CANPort`
instead of an integer.

In this repo the only WPILib CAN device is the power distribution hub. Its bus is in
`Constants.Ports`:

```java
public static class Ports {
  public static final int driverController = 0;

  // TODO: confirm which SystemCore CAN bus the PDH is wired to
  public static final CANPort pdhBus = CANPort.CAN_S0;
  public static final int pdhId = 1; // REV PDH default CAN ID (CTRE PDP is 0)
}
```

Note the `TODO`: `CAN_S0` is a placeholder until someone checks the wiring. Never guess a bus or an
ID; ask, or leave a `TODO`.

CTRE devices are different. Phoenix 6 doesn't use `CANPort`; it uses its own
`com.ctre.phoenix6.CANBus`, made from a bus name. The swerve modules use
`TunerConstants.kCANBus = new CANBus("swerve")`, and `Constants.determineBus` returns
`new CANBus("")` in simulation. See [CTRE Phoenix 6](../ctre/phoenix6.md) for how Phoenix names map
to buses.

To check a bus's health from code, `RobotController.getCANStatus(CANPort)` returns its status.

## Power distribution

`Robot` creates the power distribution hub on the bus from `Constants.Ports`:

```java
private final PowerDistribution _pdh =
    new PowerDistribution(Ports.pdhBus, Ports.pdhId, ModuleType.REV);
```

The 2026 base used `new PowerDistribution()`. In 2027 every constructor takes a `CANPort` first
(`PowerDistribution(CANPort)` or `PowerDistribution(CANPort, int, ModuleType)`). `ModuleType.REV`
means a REV Power Distribution Hub. `DogLog.setPdh(_pdh)` in the `Robot` constructor hands it to
DogLog so DogLog can log the hub's data, and `Robot.close()` closes it.

## The onboard IMU

SystemCore has an IMU built in. WPILib reads it with `org.wpilib.hardware.imu.OnboardIMU`. You tell
it how the controller is mounted with `OnboardIMU.MountOrientation`, so it knows which axis is yaw:

| Value | Meaning (from the javadoc) |
|---|---|
| `FLAT` | Mounted parallel to the ground |
| `LANDSCAPE` | Mounted vertically, long edge parallel to the ground |
| `PORTRAIT` | Mounted vertically, short edge parallel to the ground |

Useful methods: `getYawRadians()`, `getRotation2d()`, `getRotation3d()`, `resetYaw()`,
`getGyroRateZ()` (radians per second) and `getAccelX/Y/Z()` (meters per second squared).

**This repo doesn't drive with the onboard IMU.** The drivetrain's heading comes from the CTRE
Pigeon 2, through CTRE's swerve odometry. `Swerve` only logs the onboard IMU next to the Pigeon so
we can compare how much each drifts:

```java
// SystemCore's built-in IMU, logged beside the Pigeon to compare drift; not fused.
// TODO: set the MountOrientation to how SystemCore is mounted on the robot
private final OnboardIMU _onboardImu = new OnboardIMU(MountOrientation.FLAT);
```

`Swerve.logOnboardImu()` runs every loop from `Swerve.periodic()`. The javadoc doesn't say whether
`getYawRadians()` wraps around at ±180°, so the code counts full turns itself. Each loop it takes
the change since last loop, wraps that small change into [-π, π] with `MathUtil.angleModulus`, and
adds it to a running total:

```java
double yaw = _onboardImu.getYawRadians();
// refreshes the Java-side signal; CTRE's odometry thread only refreshes its own copy
double pigeonYaw = getPigeon2().getYaw().getValueAsDouble();

if (Double.isNaN(_lastOnboardYaw)) _pigeonStartYaw = pigeonYaw;
else _onboardYawTotal += MathUtil.angleModulus(yaw - _lastOnboardYaw);

_lastOnboardYaw = yaw;
```

This works whether the IMU wraps or not, as long as the robot turns less than half a turn per
loop. It then logs `Swerve/Onboard IMU/Turned Since Boot (deg)` next to the Pigeon's value and the
difference as `Swerve/Onboard IMU/Drift vs Pigeon (deg)`. The same trick works for any wrapped
angle, including `Rotation2d` (see [What changed in WPILib 2027](wpilib-2027.md)).

Simulation has an onboard IMU too (WPILib added it in alpha 6; see `OnboardIMUSim`).

## Networking

- SystemCore's network name is `robot.local`. Deploy uses it, and so does the SSH command in the
  WPILib docs (`ssh systemcore@robot.local`). If `ping robot.local` fails, WPILib's troubleshooting
  page says to try `10.TE.AM.2` (for team 334, `10.3.34.2`) when the robot is on the radio.
- You can connect over USB, SystemCore's own Wi-Fi access point, or Ethernet through the radio.
- Opening `robot.local` in a browser shows SystemCore's web page, where you update its OS.
- WPILib's docs warn that changing the default SSH password stops code deploys from working.

**NetworkTables** (NT) is how the robot and your laptop share live values. 2027 removed the old NT3
protocol, so every dashboard must speak NT4 (AdvantageScope and Elastic do). In this repo, DogLog
and Epilogue publish through WPILib's Telemetry API, so their values show up in NetworkTables under
`/Telemetry`.
[Logging and debugging](../logging-and-debugging.md) covers this.

## Logs on the robot

`DataLogManager` writes a `.wpilog` file of everything sent to NetworkTables, plus anything you log.
From its alpha-8 javadoc:

- It saves to a `logs` folder on a USB flash drive if one is plugged into SystemCore, otherwise to
  `/home/systemcore/logs`. If it started on internal storage, it checks for a USB drive every 5
  seconds and moves the file there if the file is still 10 MB or smaller.
- Files are named `WPILIB_yyyyMMdd_HHmmss.wpilog` (UTC) once the DS connects, with the event and
  match number added when the field (FMS) provides them.
- When space runs low it deletes the oldest non-match logs. Competition match logs are kept.

**Plug a USB drive into SystemCore at competitions** so match logs are easy to take home. Open the
files in AdvantageScope. When the FMS is attached, `Robot.robotPeriodic()` switches DogLog to
file-only logging to save bandwidth.

## OpModes: how you pick what the robot does

With the roboRIO you had fixed modes (autonomous, teleop, test) and picked an auto with a chooser
on a dashboard. In 2027 the Driver Station shows a list of **OpModes**, each a small class in
`frc.robot.opmodes` marked `@Teleop`, `@Autonomous` or `@Utility` ("Test" mode is now "Utility"). The
driver picks one in the DS and enables. `Robot` extends `OpModeRobot`, which finds and registers
those classes automatically.

Read [Robot loop and OpModes](../guides/robot-loop-and-opmodes.md) for the full lifecycle and this
repo's list of OpModes.

## Updating SystemCore

SystemCore's operating system is updated with a `.llupdate` file from Limelight's
[SystemCore releases page](https://github.com/LimelightVision/systemcore-os-public/releases/latest),
flashed from the web page at `robot.local`. Alpha and beta units need different files. Follow
WPILib's [Imaging your Systemcore](https://docs.wpilib.org/en/latest/docs/zero-to-robot/step-3/imaging-your-systemcore.html)
guide, and ask a mentor before you flash the team's controller.
