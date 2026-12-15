# Team 334 Robotics Docs

Everything you need to write and tune robot code for the 2027 control system, from your first line
of Java to tuning a swerve drive. Every page teaches through this repo, the **SwerveBase-CTRE**
2027 base, so the code you read here is the code you'll run.

!!! warning "2027 software is pre-release"
    SystemCore, WPILib 2027, Commands v3 and the 2027 vendor libraries are alpha and beta releases.
    APIs still move between releases. Each page names the version it was checked against; when you
    update a library, check the [WPILib changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
    and re-read the pages that use it.

## Where to start

**Never programmed before?** Go in order:

1. [Set up your computer](start/setup.md)
2. [Java basics](java/basics.md), then [classes and objects](java/classes-and-objects.md), then
   [lambdas and generics](java/lambdas-and-generics.md)
3. [Git basics](git/basics.md) and [how the team uses git](git/team-workflow.md)
4. [SystemCore](systemcore/overview.md) and the [robot loop and OpModes](guides/robot-loop-and-opmodes.md)
5. [Commands v3](guides/commands-v3.md)
6. [This codebase](guides/overview.md)

**Coming from 2026 or earlier?** Read [what changed in WPILib 2027](systemcore/wpilib-2027.md),
then [Commands v3](guides/commands-v3.md) (v2 habits break here), then
[this codebase](guides/overview.md).

**Working on a specific part of the robot?**

| You want to... | Read |
|---|---|
| Talk to motors, encoders, the gyro | [CTRE Phoenix 6](ctre/phoenix6.md), [Phoenix Tuner X](ctre/tuner-x.md) |
| Add or update a library | [Vendordeps](vendordeps.md) |
| Use AprilTags to find the robot's pose | [AprilTags and pose estimation](vision/apriltags.md), [Vision in this codebase](guides/vision-photonvision.md) |
| Make an auto | [Autos with Choreo](guides/autos-choreo.md) |
| Simulate a mechanism, drive LEDs | [Mechanism sim and LEDs](guides/mechanism-sim-and-leds.md) |
| Figure out what the robot did | [Logging and debugging](logging-and-debugging.md) |
| Tune gains | [Tuning mechanisms](tuning/mechanisms.md), [tuning swerve](tuning/swerve.md) |

## Versions

Checked against the committed versions on the `wpilib-2027` branch:

| Software | Version |
|---|---|
| WPILib (GradleRIO) | `2027.0.0-alpha-8` |
| CTRE Phoenix 6 | `26.70.0-alpha-2` |
| PhotonLib | `dev-v2027.0.0-alpha-2-89-g4b8d9b50` |
| LimelightLib 2 | `2027.1.6-alpha7` |
| ChoreoLib | `2027.0.0-alpha-3` |
| DogLog | `2027.4.0` |

Autos on this branch use Choreo. The `bline` branch replaces Choreo with
[BLine](https://docs.bline.run) path following.

## Working on these docs

The site is built with [Zensical](https://zensical.org) from the `docs/` folder. See
[building these docs](start/building-these-docs.md) to preview your changes. Design specs and plans
in `docs/superpowers/` are working records and aren't part of the site.
