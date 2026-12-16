# AprilTags and pose estimation

This page explains the ideas behind vision pose estimation: what a tag is, which coordinate frames
are in play, how a camera image becomes a robot pose, and how that pose is blended with odometry.
[Vision with PhotonVision](../guides/vision-photonvision.md) covers how this repo is wired up
(adding a camera, the filters, logging). Read this page first, then that one.

!!! warning "Pre-release software"
    Checked against WPILib `2027.0.0-alpha-8`, PhotonLib `dev-v2027.0.0-alpha-2-89-g4b8d9b50`,
    Phoenix 6 `26.70.0-alpha-2` and LimelightLib 2 `2027.1.6-alpha7`. PhotonVision and the
    2027 field APIs are still changing.

## What an AprilTag is

An **AprilTag** is a printed black-and-white square, like a simple QR code. A camera can find its
four corners and read its **ID** (a number) quickly and reliably, even from across the field.

FRC uses tags from the **36h11** family, 6.5 inches across, since 2024. PhotonLib's tag model says
so: `TargetModel.kAprilTag36h11` is "the model of AprilTags in the 36h11 family used by FIRST in FRC
2024 and later years". (2023 used the 16h5 family.)

The ID is what makes tags useful. Every tag is bolted to a known spot on the field. If the robot
knows *where tag 7 is* and *what tag 7 looks like from the camera*, it can work out where the camera
is, and from that, where the robot is.

## Field layouts

A **field layout** lists every tag's ID and its 3D pose on the field. WPILib 2027 ships them in
`org.wpilib.fields`. This repo loads one in `Constants.FieldConstants`:

```java
public static final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

static {
  centerOrigin(field);
}
```

- 2026 has two layouts, `FRC_2026_REBUILT_WELDED` and `FRC_2026_REBUILT_ANDY_MARK`, because the two
  field vendors build slightly different fields. Use the one your event uses.
- The welded file is 16.541 m by 8.069 m and has 32 tags. Each tag has a translation (x, y, z in
  meters) and a rotation.
- `field.getTagPose(id)` returns an `Optional<Pose3d>`. It is empty when the layout has no tag with
  that ID, so always handle the empty case. `Swerve.collectEstimates` does:

```java
FieldConstants.field.getTagPose(id).ifPresent(pose -> _detectedTags.add(pose));
```

For a practice space with your own tags, `FieldConstants` has commented-out code that loads
`src/main/deploy/test-tag-layout.json` with `Field.loadFromFile(...)` instead.

## Coordinate frames

A **coordinate frame** is a choice of where (0, 0, 0) is and which way the axes point. Pose
estimation is mostly about converting between frames correctly, so learn these.

**Robot frame** (WPILib's convention): +X points forward out of the robot, +Y points left, +Z
points up. Angles are counter-clockwise positive. A camera's position on the robot is given in this
frame.

**Field frames.** Two are in use:

| Frame | Origin | +X points | Who uses it |
|---|---|---|---|
| Blue wall | blue alliance wall, right corner | toward the red wall | field JSON files, PhotonVision's uploaded layout, Limelight (`MT1_WPIBLUE`/`MT2_WPIBLUE`), Choreo paths |
| Center/Red | center of the field | away from the red wall (toward blue) | this robot's pose, `getTagPose`, everything in `Swerve` |

`FieldConstants.centerOrigin` moves the origin to the field center and turns it 180 degrees:

```java
f.setOrigin(
    new Pose3d(
        f.getFieldLength() / 2, f.getFieldWidth() / 2, 0, new Rotation3d(0, 0, Math.PI)));
```

After that, `getTagPose` returns every tag in the Center/Red frame. A nice side effect: the field
runs from `-length/2` to `+length/2`, so "is this pose on the field?" is just
`Math.abs(x) <= length / 2`.

Data that arrives in the blue-wall frame needs converting with the field's origin
(`field.getOrigin()`): a blue-wall pose becomes `bluePose.relativeTo(origin)` in Center/Red, and a
Center/Red heading becomes `heading.plus(origin.getRotation())` in blue-wall. `LimelightCamera` does
both. Choreo paths (still blue-wall in ChoreoLib alpha-3) are deliberately not converted; autos wait
for Choreo's center-origin release. See [This codebase](../guides/overview.md) for the AdvantageScope
setting that matches the Center/Red frame.

## Calibration and the robot-to-camera transform

A camera needs two kinds of calibration before its pose estimates mean anything.

**1. Lens calibration (intrinsics).** Every lens bends the image a little. PhotonVision measures
this in its web UI. From its docs: "your camera must be calibrated at the desired resolution", and
the data "is specific to each physical camera, as well as each individual resolution." It
recommends a ChArUco board, at least 12 images covering the whole view, and a mean error "usually
less than 1 pixel". Recalibrate if you change the resolution or swap the camera.

**2. Where the camera sits on the robot (extrinsics).** This is a `Transform3d` from the robot's
center (at floor height) to the camera, in `Constants.VisionConstants`:

```java
new Transform3d(
    new Translation3d(Units.inchesToMeters(12), 0, Units.inchesToMeters(8)),  // 12 in forward, 8 in up
    new Rotation3d(0, -Units.degreesToRadians(15), 0)),                     // roll, pitch, yaw
```

`Rotation3d(roll, pitch, yaw)` takes radians, each counter-clockwise around the X, Y and Z axes
("point your right thumb along the positive axis direction, your fingers curl in the direction of
positive rotation", from its javadoc). **Pitch sign:** pitch turns around +Y, which points left.
With your right thumb pointing left, your fingers curl the front of the camera *down*. So positive
pitch tilts the camera down, and the repo's `-15` degrees tilts it **up**. A camera facing backward
also gets yaw `Math.PI`.

A wrong transform shifts every estimate, and the error grows the farther away the tags are. To check
the rotation part, look at `Vision/Camera Rotation Error/<camera>/x (roll, deg)`, `y (pitch, deg)`
and `z (yaw, deg)` (from team 4481's method). They compare the camera rotation in your constants
with the rotation vision measured. A positive error means the constant should be smaller.

Limelights are different: you enter the camera's pose in the Limelight web UI, not in code.

## Solving for a pose

### One tag: PnP and the ambiguity problem

**PnP** ("Perspective-n-Point") is the math that finds where a camera is from points whose 3D
positions you know (the four tag corners) and where they appear in the image (pixels).

With only one tag, all four points lie on one flat square. Two different camera poses can then
explain the same image almost equally well: one seen from slightly left, one from slightly right.
This is the **ambiguity problem**, and it makes single-tag estimates "flip" between two spots.
PhotonVision gives you both answers (`getBestCameraToTarget()` and `getAlternateCameraToTarget()`)
and a score:

> Get the ratio of best:alternate pose reprojection errors, called ambiguity. This is between 0 and
> 1 (0 being no ambiguity, and 1 meaning both have the same reprojection error). Numbers above 0.2
> are likely to be ambiguous.
> (`PhotonTrackedTarget.getPoseAmbiguity()` javadoc)

This repo rejects single-tag estimates at `VisionConstants.ambiguityThreshold = 0.2`.

### One tag plus the gyro: `PNP_DISTANCE_TRIG_SOLVE`

PhotonVision's `PoseStrategy.PNP_DISTANCE_TRIG_SOLVE` sidesteps the flip. It takes the *distance* to
the best tag and the robot's **gyro heading at the moment the frame was taken**, then places the
robot with trigonometry. Its heading is simply the gyro heading. The estimator must be fed heading
history, which `VisionPoseEstimator.update()` does for every frame:

```java
double t = result.getTimestampSeconds();
var gyro = _gyroAtTime.apply(t);          // Swerve::getHeadingAtTime
_poseEstimator.addHeadingData(t, gyro);
```

This repo uses the trig answer only to **choose** between the two PnP solutions: whichever is closer
to the trig position wins, and the kept pose is that full 3D PnP pose (`processEstimate`, "trig solve
only disambiguates; final pose stays the full 3D PnP pose"). The loser is logged as
`Alternate Pose`.

### Two or more tags: multi-tag on the coprocessor

With two or more tags the corners are no longer on one plane, so there is only one good answer, and
more points means less noise. PhotonVision solves this on the coprocessor
(`PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR`) against the layout you uploaded to it.
`PhotonPoseEstimator.estimateCoprocMultiTagPose` then converts the result into our frame using the
field's origin. Its javadoc notes multi-tag "needs to be enabled on the PhotonVision web UI as
well".

The repo tries multi-tag first and falls back to the trig solve:

```java
var est = _poseEstimator.estimateCoprocMultiTagPose(result);
if (est.isEmpty()) est = _poseEstimator.estimatePnpDistanceTrigSolvePose(result);
if (est.isEmpty()) continue;
```

One more fix: PhotonVision reported every visible tag as "used", even tags left out of the solve,
so the repo keeps only the IDs in `getMultiTagResult().get().fiducialIDsUsed` (a bug found by team
340). Frames with a tag our layout doesn't know are skipped.

### Limelight: MegaTag1 and MegaTag2

Limelight solves the pose on the camera and offers two methods:

- **MegaTag1** solves the whole pose, heading included, from the tags. Limelight's docs say that
  with more than one tag "it is resilient to individual tag ambiguities", but with a single tag
  "there is still some risk of ambiguity flipping".
- **MegaTag2** "assumes that you know your robot's heading (yaw)". Robot code sends the yaw every
  frame with `Limelight.setRobotOrientation(...)`, and in return gets an estimate that is
  "ambiguity-free" and good "given a single tag". Its heading is your own gyro sent back.

MegaTag2 wants yaw in the **blue-wall frame**, in degrees (0 = robot facing the red alliance wall,
as Limelight's older `LimelightHelpers` javadoc put it), so `LimelightCamera.update` converts
first:

```java
var blueYaw = heading.plus(_origin.getRotation());
_limelight.setRobotOrientation(blueYaw.getDegrees(), Math.toDegrees(yawRate), 0, 0, 0, 0, true);
```

Then, for each frame from `readResultsQueue()`, it uses `PoseEstimateType.MT1_WPIBLUE` (MegaTag1)
when it sees 2+ fielded tags and `MT2_WPIBLUE` otherwise.

| Method | Runs on | Heading comes from | Used here when |
|---|---|---|---|
| Multi-tag PnP | PhotonVision coprocessor | the tags | 2+ tags in the solve |
| Single-tag PnP, trig solve picks | robot | the one tag (the gyro only picks which PnP answer) | 1 tag |
| MegaTag1 | Limelight | the tags | 2+ tags |
| MegaTag2 | Limelight | our gyro (sent to it) | 1 tag |

## Latency and timestamps

A camera frame is not news when it arrives. The image was captured, processed on the coprocessor,
and sent over the network, so by the time robot code reads it the robot has moved. If you treated
the estimate as "where the robot is now", a fast-moving robot would get pulled backward every frame.

So every estimate carries the time the frame was **captured**. The pose estimator keeps a short
history of odometry poses. When a measurement arrives, it looks up the odometry pose at that past
time, applies the correction there, and carries it forward to now. WPILib's `PoseEstimator` javadoc
calls this fusing "latency-compensated vision measurements". CTRE's swerve drivetrain does the same
job in its own native code; this repo calls it like this (`Swerve.periodic()`):

```java
addVisionMeasurement(
    e.pose().toPose2d(),
    fpgaToCurrentTime(e.timestamp()),
    VecBuilder.fill(stdDevs[0], stdDevs[1], thetaStdDevs));
```

CTRE's javadoc says the timestamp must use "the same epoch as `Utils#getCurrentTimeSeconds`", which
is why `fpgaToCurrentTime` converts it first. Accepted estimates are also sorted by timestamp before
they are added.

!!! warning "Unverified"
    Three clocks have to agree, and nobody has checked them on SystemCore yet:

    - PhotonVision stamps frames "in the Time Sync Server's time base", which should match robot
      time because the robot runs the server.
    - `LimelightCamera` assumes Limelight's timestamps are in the same time base as
      `Timer.getMonotonicTimestamp()`.
    - `Swerve.fpgaToCurrentTime` is a `shortcut:` copy of a helper Phoenix 26.70 removed, with a note
      to "verify the epochs on SystemCore hardware".

    To check on the robot: `Vision/<limelight>/Estimate Age (s)` should be small and positive
    (about the camera latency), and accepted estimates should line up with odometry while driving.

## Standard deviations and fusion

A **standard deviation** (std dev) is how far off you expect a measurement to be, in its own units
(meters for x and y, radians for heading). A small std dev means "trust this"; a large one means
"barely trust this".

The pose estimator blends odometry and vision like a Kalman filter: each vision measurement pulls
the estimate toward it, by an amount set by how uncertain odometry is compared to how uncertain the
measurement is. Odometry's std devs use CTRE's defaults here (this repo doesn't set them), so treat
the vision numbers as relative knobs, not real distances.

`VisionPoseEstimator.buildEstimate` computes them the same way for every camera:

```java
double tagAmountStdDevsScaler = tagAmount == 1 ? VisionConstants.singleTagStdDevsScaler : 1;
double base = Math.pow(avgTagDistance, 2) * tagAmountStdDevsScaler * cameraStdDevsScaler;
```

- **Distance squared.** A one-pixel error turns into a bigger position error the farther away the
  tag is, so trust drops fast with distance. Twice as far means four times the std dev.
- **Single-tag penalty.** One tag is multiplied by `singleTagStdDevsScaler` (5). Two or more tags use
  1. It's a penalty for one tag, not a smooth scale by tag count.
- **Per camera.** `cameraStdDevsScaler` lets you trust a low-resolution or wide-angle camera less.
- x and y are then multiplied by `translationStdDevsScaler` and heading by `thetaStdDevsScaler`.

Example with the test cameras (scaler `0.2`): one tag at 2 m gives `2² × 5 × 0.2 = 4`; two tags at
2 m give `0.8`; one tag at 4 m gives `16`. For PhotonVision cameras, `avgTagDistance` is measured
from each tag to the estimated robot pose; Limelights report their own `avgTagDist`.

To make the estimator ignore one part of a measurement, the repo sets its std dev to
`VisionPoseEstimator.IGNORED_STD_DEV` (999999999).

## Filtering bad estimates

A bad estimate with a small std dev can throw the robot's pose across the field, so some are dropped
before they reach the estimator. `buildEstimate` marks an estimate invalid when:

| Check | Rule | Constant |
|---|---|---|
| Ambiguous single tag | ambiguity at or above the threshold | `ambiguityThreshold` (0.2) |
| Off the field | x or y farther from the center than half the field size, plus a margin | `xBoundMargin`, `yBoundMargin` |
| Floating or sunk | `z` outside plus or minus the margin (the robot is on the floor) | `zBoundMargin` |
| Too far | average tag distance over the camera's limit | single-tag / multi-tag max distance |

Rejected estimates are logged at `Swerve/Rejected Estimates`, so you can see what was thrown away.
CTRE's javadoc also recommends "only adding vision measurements that are already within one meter
or so of the current pose estimate". This repo does **not** do that check. If you see the pose jump
after a bad frame, that's a filter you could add.

## When vision may set the heading

The Pigeon gyro is very good at heading over a match; vision heading is noisier, especially while
moving. MegaTag2 only hands back our own gyro heading, so "correcting" the gyro with it fixes
nothing. A PhotonVision single-tag estimate keeps the heading from one tag's PnP, which is exactly
the ambiguous case above. So vision corrects x and y always, but heading only from a 2+ tag solve
while the robot is disabled or nearly still. The details and the speed limits are in
[Heading source](../guides/vision-photonvision.md#heading-source).

## Sun, glare and HDR

Bright sunlight or a window behind the tags can wash out the image so tags stop being detected.
The repo can alternate each camera between a normal-exposure and a low-exposure pipeline (team
1156's trick), off by default. How to set it up and test it is in
[Vision with PhotonVision](../guides/vision-photonvision.md).

## Where to look when vision looks wrong

| Key | Tells you |
|---|---|
| `Is <camera> Connected` | the camera is talking to the robot |
| `Swerve/Detected Tags` | which tags were seen this loop (shows on AdvantageScope's 3D field) |
| `Swerve/Accepted Estimates`, `Swerve/Rejected Estimates` | what was fused and what was dropped |
| `Swerve/<camera>/Estimate/...` (PhotonVision), `Vision/<limelight>/Estimate/...` | pose, tags, std devs, valid flag per frame |
| `Vision/<limelight>/Estimate Age (s)` | how old a Limelight frame is when read (the timestamp check) |
| `Vision/Camera Rotation Error/<camera>/...` | whether the robot-to-camera rotation is right |
| `Vision/<camera>/Valid Pose Interval (s)` | how often the camera produces a usable pose |

[Logging and debugging](../logging-and-debugging.md) explains how to open these in AdvantageScope.
