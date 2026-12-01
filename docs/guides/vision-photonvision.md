# Vision with PhotonVision

Cameras running [PhotonVision](https://photonvision.org) see AprilTags. Each camera's results become
robot pose estimates, which are filtered and fused into the swerve odometry.

## Setup

- **Coprocessor**: flash or update PhotonVision to the 2027 build that matches the `photonlib`
  vendordep (a dev build right now). The coprocessor and robot code must use matching versions.
- **Field layout**: upload the season's tag layout in PhotonVision so the coprocessor can do
  multi-tag solves. The coprocessor uses the normal blue-corner layout; the robot code converts its
  results to the Center/Red frame automatically.
- **Camera names** in PhotonVision must match the names in `Constants.VisionConstants`.

## Adding a camera

1. Add constants in `Constants.VisionConstants`:

   ```java
   public static final VisionPoseEstimatorConstants frontCam =
       new VisionPoseEstimatorConstants(
           "front-cam",                                   // PhotonVision camera name
           new Transform3d(                               // robot center -> camera
               new Translation3d(Units.inchesToMeters(12), 0, Units.inchesToMeters(8)),
               new Rotation3d(0, -Units.degreesToRadians(15), 0)),  // negative pitch = tilted up
           0.2,                                           // this camera's std dev scaler
           4,                                             // max distance (m) for single-tag
           6);                                            // max distance (m) for multi-tag
   ```

   The transform is measured from the robot's center at floor height: +X forward, +Y left, +Z up.
   A back camera also turns around: yaw `Math.PI`.

2. In `Swerve`, build it and add it to `_cameras`:

   ```java
   @Logged(name = VisionConstants.frontCamName)
   private final VisionPoseEstimator _frontCam =
       VisionPoseEstimator.buildFromConstants(VisionConstants.frontCam, this::getHeadingAtTime);

   private final List<VisionPoseEstimator> _cameras = List.of(_frontCam, _backCam);
   ```

The base ships with two **test cameras** (`front-cam`, `back-cam`) at made-up positions so vision
sim works; replace them with the real robot's cameras.

## How an estimate is made

Every loop, `Swerve.periodic()` calls `update()` on each camera. For each new camera frame:

1. **Multi-tag on the coprocessor** if two or more tags are visible (most accurate).
2. Otherwise **single tag + gyro**: PhotonVision's trig solve using the tag and the robot's heading
   at the frame's timestamp.
3. Frames that use a tag our field layout doesn't have are skipped.

## Filters

An estimate is **rejected** if any of these are true (`VisionPoseEstimator.processEstimate`):

| Filter | Constant |
|---|---|
| single-tag ambiguity too high | `VisionConstants.ambiguityThreshold` |
| pose outside the field (plus a margin), or too high / low | `x/y/zBoundMargin` |
| tags too far away | the camera's single-tag / multi-tag max distance |

Accepted estimates get standard deviations (how much to trust them) that grow with
distance² and are multiplied by `singleTagStdDevsScaler` (single tag),
`translationStdDevsScaler` / `thetaStdDevsScaler`, and the camera's own scaler. They are sorted by
timestamp and passed to CTRE's `addVisionMeasurement`.

Set `Swerve`'s "Ignore Vision Estimates" to drop all of them (for example while testing odometry).

## Logging

- `Swerve/Accepted Estimates`, `Swerve/Rejected Estimates`, `Swerve/Detected Tags` (poses you can
  show in AdvantageScope's 3D field)
- `Is <camera> Connected`, plus per-camera estimate details

## Simulation

In sim, PhotonVision's `VisionSystemSim` renders the field's tags for every camera in `_cameras`
from the simulated pose, so the whole pipeline (estimates, filters, fusion) runs without hardware.
The sim uses the blue-corner tag layout, the same as a real coprocessor.

## Known issues / TODOs

- **Timestamps**: Phoenix 26.70 removed `Utils.fpgaToCurrentTime`. `Swerve` has a local
  replacement (marked `shortcut:`); check it on SystemCore before trusting vision.
- **Version matching**: a mismatched PhotonVision coprocessor and `photonlib` can break the
  connection or the result format; update both together.
