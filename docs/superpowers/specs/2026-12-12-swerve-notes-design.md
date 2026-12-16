# Team 334 swerve notes: design (approved 2026-12-12)

Source: the team's "Team 334 Swerve Drive Notes", agreed in chat.

## Vision and heading
- PhotonVision cameras stay on `VisionPoseEstimator`. A new `LimelightCamera` wraps the LimelightLib 2 vendordep (updated 2026-12-13; it first wrapped a ported `LimelightHelpers`). Limelights are optional and listed in `Constants`; the list may be empty. An unplugged Limelight reports a fault (FaultLogger, like the Photon cameras) and logs "Is <name> Connected".
- Both camera kinds feed the same accepted/rejected estimate lists in `Swerve`.
- **Heading gate.** Vision theta is fused only when the estimate is a multi-tag solve (2+ tags) and the robot is disabled or nearly still. Otherwise theta std dev is set to "ignore", so the Pigeon alone sets heading.
  - A single-tag PnP heading is noisy and ambiguous (the trig solve only picks which of the two answers to keep), and Limelight MegaTag2's heading is the gyro heading we send it, so neither may correct heading. Limelight MegaTag1 and Photon multi-tag with 2+ tags can.
  - "Nearly still" means measured speed < 0.25 m/s **and** |omega| < 0.25 rad/s. Both are tunable constants. A yaw-rate gate alone (e.g. pi/2) lets full-speed straight driving through.
  - The rule is applied per estimate. Tags are not summed across cameras.
- **SystemCore IMU.** `OnboardIMU` is logged only (yaw, rate, and drift vs. Pigeon, measured as deltas from boot). Fusing it with the Pigeon waits for approval.
- **HDR.** Each camera has an on/off tunable, default off. When on, it alternates the shade and sun pipelines every 250 ms (team 1156's trick). Each camera logs the interval between valid poses. Photon cameras also log requested vs. actual pipeline index (1156 saw 0.5-10 s switch lag).

## Robot updates
- Defense mode is removed completely: Swerve code, constants, the dpad-up binding, and its test.
- Pigeon 3.0 runs on the `Pigeon2` API (Phoenix 26.3.1+), so there is no code change. A pit checklist covers firmware, mount calibration, CCW+ yaw, a 10-turn drift check vs. the onboard IMU, and the wheel-radius re-check.

## WPILib 2027 checks
- v2 `Commands.run`: audit only (none found so far).
- `Rotation2d` wrap: audit only (all uses so far are wrapped deltas).
- Teleop: two OpModes. **Comp Drive** has full speed. **Testing Drive** has lower translation and rotation limits, which are safer in the pit. Each sets its caps in `start()`. SysId OpModes are grouped by mechanism on the DS: "Swerve SysId".

## CTRE Phoenix 6
- Drive closed loop changes to `TorqueCurrentFOC`; steer stays on `Voltage`. The drive gains become amps, so they are zeroed with a TODO. They're tuned by hand, kS then kP with kV = 0, per CTRE (Chief Delphi, Dec 2025); SysId doesn't fit TorqueCurrentFOC, so the Translation SysId stays on volts with its OpModes commented out. (Revised 2026-12-13: an earlier version ran the translation SysId in amps.) Until tuned, auto and `driveFacing` won't track.

## BLine
- A `bline` branch off `wpilib-2027` (not main) gets the BLine-Lib 2027 vendordep. `Autos` follows BLine paths. Choreo is removed on that branch only.

## Non-goals
- Fusing the Pigeon with the SystemCore IMU.
- Any Pigeon 3 code path.
- Changing who owns vision filtering.
