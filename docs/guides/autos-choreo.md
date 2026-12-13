# Autos with Choreo

Autos follow paths made in [Choreo](https://choreo.autos). Choreo plans time-optimal paths for your
robot's real limits; robot code just plays them back.

## Versions

Use the **Choreo 2027 alpha 3** app with ChoreoLib `2027.0.0-alpha-3` (the vendordep). That release
is a transitional SystemCore build: it works with WPILib 2027 but still saves paths in the **2026
format**, with the origin at the **blue alliance wall corner**
([Choreo PR #1514](https://github.com/SleipnirGroup/Choreo/pull/1514)).

!!! warning "Autos won't line up until Choreo moves to the center origin"
    The robot uses the Center/Red frame (origin at the field center), but Choreo alpha-3 paths are
    still in the blue-wall frame, and the code follows them **as-is**, without converting. So an
    auto drives to the wrong place for now. A later Choreo release is expected to save paths with
    the field-center origin; once you update the Choreo app and the ChoreoLib vendordep, paths and
    robot share one frame and autos work with no code change (TODO in `Autos`).

## Making a path

1. Open `src/main/deploy/choreo/config.chor` in Choreo. It holds the robot config (mass, MOI, wheel
   radius, gearing, bumpers, motor limits) and saved poses. Keep it matching the real robot.
2. Add a trajectory, place waypoints (blue side), add constraints, and **Generate**.
3. Save. Choreo writes `<name>.traj` next to `config.chor`; it deploys with the code.

Paths are always drawn for the **blue** alliance. The code flips them for red.

## How an auto runs

`Autos.followTrajectory(name, resetOdometry)` (in `frc.robot.commands.Autos`):

1. **Loads the `.traj` when the command is built**, which happens when the auto OpMode is selected
   in the Driver Station (pre-match, while disabled), so nothing slow happens at auto start.
2. If the file is missing or has no samples (saved but never generated), it returns a command that
   only reports a fault, instead of crashing.
3. When it starts: reads the alliance, logs the path, and (if `resetOdometry`) resets the pose to
   the path's start.
4. Every loop: samples the path at the elapsed time, **flips it for red**, and hands the sample
   as-is to `Swerve.followTrajectory`, which adds pose correction from `HolonomicController` and
   Choreo's per-wheel force feedforward.
5. When it ends or is canceled: sets the swerve to idle.

Choreo does the red flip (a half turn about the field center). `AutosTest` checks the flipped start.

Even in the right frame, an auto only tracks once the drive gains (TorqueCurrentFOC) and the pose
PID gains are tuned; both start at 0 ([Tuning swerve](../tuning/swerve.md)).

Logged keys: `Auto/Current Trajectory` (the path actually driven, flipped on red),
`Auto/Current Trajectory Name`, `Auto/Current Trajectory Duration`,
`Auto/Current Trajectory Is Active`.

## Adding an auto

1. Make and generate the path in Choreo, for example `TwoPiece.traj`.
2. Add a factory to `Autos`:

   ```java
   public Command twoPiece() {
     return followTrajectory("TwoPiece", true);
   }
   ```

   For multi-step autos, compose with a coroutine:

   ```java
   public Command twoPiece() {
     var toReef = followTrajectory("ToReef", true);
     var back = followTrajectory("Back", false);
     return Command.noRequirements(co -> {
           co.await(toReef);
           co.await(score());          // a mechanism command
           co.await(back);
         })
         .named("Two Piece");
   }
   ```

   Build the path commands outside the coroutine (as above) so their files load at selection time.

3. Add an OpMode in `frc.robot.opmodes.AutoOpModes`:

   ```java
   @Autonomous(name = "Two Piece")
   public static class TwoPiece extends CommandOpMode {
     public TwoPiece(Robot r) {
       super(r.autos().twoPiece());
     }
   }
   ```

4. Pick **Two Piece** under Autonomous in the Driver Station.

## Picking autos

In 2027 the Driver Station's OpMode list is the auto chooser; there is no SmartDashboard chooser.
WPILib 2027 replaced `SendableChooser` with `Selectable` (Tunables), but dashboard support for it
(e.g. Elastic) is not confirmed yet.

## Not supported yet

- Choreo **event markers** (ChoreoLib's marker triggers are part of its Commands v2 auto layer,
  which isn't used here).
- Split trajectories are loaded but not stepped through automatically.

## Troubleshooting

- **Robot drives to the wrong place**: expected until Choreo saves center-origin paths (see the
  warning under Versions). After that, check AdvantageScope's coordinate system is
  **Center/Red (Systemcore)** and that the path was drawn on the blue side.
- **Robot doesn't follow the path, or drifts off it**: the drive gains (TorqueCurrentFOC) and the
  pose PID gains start at 0. Tune the drive kS and kP first, then the pose PID.
- **"Missing or empty trajectory" alert**: the file name in `Autos` doesn't match, or the path was
  saved without generating.
- **Auto starts late / loop overruns at auto start**: the old 2026 workaround (longer watchdog
  timeout + class preloading) was removed; restore it from commit `4ebea63` if needed.
