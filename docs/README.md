# SwerveBase-CTRE Docs

Guides for the 2027 (SystemCore, WPILib 2027, Commands v3) swerve base.

## Understanding the code

1. [Overview](guides/overview.md): what is in the project, how the pieces connect, running sim
2. [Robot loop and OpModes](guides/robot-loop-and-opmodes.md): `OpModeRobot`, OpModes, `robotPeriodic`, where periodic code goes
3. [Commands v3](guides/commands-v3.md): mechanisms, coroutine commands, triggers, default commands, v2 to v3 cheat sheet
4. [Autos with Choreo](guides/autos-choreo.md): making paths, the auto follower, alliance flipping, adding an auto
5. [Vision with PhotonVision](guides/vision-photonvision.md): cameras, pose estimation, filters, heading source, Limelights, HDR, vision sim

## Tuning on a real robot

6. [Tuning mechanisms](tuning/mechanisms.md): feedforward and PID gains, SysId, elevators and arms
7. [Tuning swerve](tuning/swerve.md): Phoenix Tuner X, wheel radius, SysId for drive (amps), steer and rotation, Pigeon 3 swap

## Design records

- [`superpowers/specs`](superpowers/specs) and [`superpowers/plans`](superpowers/plans): the 2027 migration design and plan

Versions these docs were written against: WPILib `2027.0.0-alpha-8`, Phoenix 6 `26.70.0-alpha-2`,
ChoreoLib `2027.0.0-alpha-3`, DogLog `2027.3.0`, PhotonLib 2027 dev build. These are alpha releases;
check the [WPILib changelog](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
when updating.
