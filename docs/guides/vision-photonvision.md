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

An estimate is **rejected** if any of these are true (`VisionPoseEstimator.buildEstimate`, shared
with Limelights):

| Filter | Constant |
|---|---|
| single-tag ambiguity too high | `VisionConstants.ambiguityThreshold` |
| pose outside the field (plus a margin), or too high / low | `x/y/zBoundMargin` |
| tags too far away | the camera's single-tag / multi-tag max distance |

Accepted estimates get standard deviations (how much to trust them) that grow with
distance² and are multiplied by `singleTagStdDevsScaler` (single tag),
`translationStdDevsScaler` / `thetaStdDevsScaler`, and the camera's own scaler. They are sorted by
timestamp and passed to CTRE's `addVisionMeasurement`.

To drop all of them (for example while testing odometry), set `_ignoreVisionEstimates` to `true` in
`Swerve` and redeploy. It's logged as "Ignore Vision Estimates" but can't be changed from a
dashboard.

## Heading source

Vision always corrects x/y. It corrects **heading** only when both are true
(`Swerve.visionMayCorrectHeading`):

- the estimate used **2+ tags**. A single tag's PnP heading is noisy and can flip between the two
  ambiguous solutions (the trig solve only picks which one to keep), and Limelight MegaTag2's
  heading is our own gyro fed back, so neither can be trusted to correct the gyro.
- the robot is **disabled**, or **nearly still**: under `VisionConstants.headingMaxLinearVelocity`
  and `headingMaxAngularVelocity`, checked on both raw and filtered velocity. A yaw-rate limit alone
  would let full-velocity straight driving through.

Otherwise the theta std dev is set to `IGNORED_STD_DEV`, and the Pigeon alone sets heading. A
camera's `ignoreThetaEstimate` still forces its heading off entirely.

## Limelights

Optional: list them in `VisionConstants.limelights` (empty = none, and nothing runs). Each one is a
`LimelightCamera` that talks to the camera through the **LimelightLib 2** vendordep
(`vendordeps/LimelightLib-alpha7.json`, package `com.limelightvision`, class `Limelight`;
[docs](https://docs.limelightvision.io/docs/docs-limelight/apis/limelight-lib)). Set the camera's
pose in the Limelight web UI.

- Every loop it reads **every frame** since the last loop (`readResultsQueue()`), not just the
  newest, so no frame is dropped or counted twice.
- Per frame: MegaTag1 (`PoseEstimateType.MT1_WPIBLUE`, solves heading) with 2+ fielded tags,
  otherwise MegaTag2 (`MT2_WPIBLUE`, heading always ignored), which gets our heading every loop
  through `setRobotOrientation(...)`.
- Frames LimelightLib flags as broken (stale, missing pose, decode error, no timestamp) are
  skipped. Quality checks (ambiguity, distance, field bounds) are left to our own filter, so
  Limelight and PhotonVision estimates are judged the same way.
- An unplugged camera (`isConnected()` false) reports a FaultLogger error.

The Limelight works in the blue-wall frame, so `LimelightCamera` converts with the field's origin:
poses come back with `relativeTo(origin)` and the heading goes out plus the origin's rotation.
(LimelightLib also offers `MT1_CENTERED`/`MT2_CENTERED`, a field-center frame, but its docs don't
say which way +X points, so the code sticks to the blue-wall output it can convert exactly.)

## HDR (sun vs shade)

Team 1156's trick for sunny venues: set up two pipelines on every camera, index
`VisionConstants.shadePipeline` (normal exposure) and `sunPipeline` (much lower exposure). Turn on
the `Vision/<camera>/HDR` tunable and that camera alternates between them every `hdrSwitchPeriod`
(250 ms). About half the frames are on the wrong pipeline, but a good one comes up at least every
0.5 s. It's off by default; turning it off returns the camera to the shade pipeline.

To test it, compare `Vision/<camera>/Valid Pose Interval (s)` with HDR off and on, facing the sun
and in shade. On PhotonVision cameras, also compare `Requested Pipeline` with `Actual Pipeline`:
1156 saw PhotonVision take 0.5-10 s to follow a switch
([thread](https://www.chiefdelphi.com/t/blinded-by-the-sun-no-more-tip-for-gotham-nyc-teams/518219)).
If ours lags like that, use HDR on Limelights only.

## Logging

- `Swerve/Accepted Estimates`, `Swerve/Rejected Estimates`, `Swerve/Detected Tags` (poses you can
  show in AdvantageScope's 3D field)
- `Is <camera> Connected`, plus per-camera estimate details
- `Vision/<camera>/Valid Pose Interval (s)`, `Requested Pipeline`, `Actual Pipeline`
- `Swerve/Onboard IMU/*`: SystemCore's IMU (logged only, not fused) beside the Pigeon, with
  `Drift vs Pigeon (deg)`. Set its `MountOrientation` in `Swerve` to match how SystemCore is
  mounted.

## Simulation

In sim, PhotonVision's `VisionSystemSim` renders the field's tags for every camera in `_cameras`
from the simulated pose, so the whole pipeline (estimates, filters, fusion) runs without hardware.
The sim uses the blue-corner tag layout, the same as a real coprocessor.

## Known issues / TODOs

- **Timestamps**: Phoenix 26.70 removed `Utils.fpgaToCurrentTime`. `Swerve` has a local
  replacement (marked `shortcut:`); check it on SystemCore before trusting vision.
- **Version matching**: a mismatched PhotonVision coprocessor and `photonlib` can break the
  connection or the result format; update both together.
