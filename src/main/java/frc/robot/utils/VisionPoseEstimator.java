// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.utils;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Seconds;

import dev.doglog.DogLog;
import frc.lib.fault.FaultLogger;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.Robot;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.function.Function;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.targeting.PhotonTrackedTarget;
import org.wpilib.epilogue.Logged;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.Timer;
import org.wpilib.tunable.TunableBoolean;

/** Handles pose estimation coming from a single PhotonVision camera. */
public class VisionPoseEstimator implements AutoCloseable {
  /** The camera's NT name. */
  @Logged(name = "Camera Name")
  public final String camName;

  /**
   * Std devs scaler based on this specific camera, increase it if the resolution is lowered on this
   * camera, if the fov is high, etc.
   */
  @Logged(name = "Camera Std Devs Scaler")
  public final double cameraStdDevsScaler;

  /** The location of the camera relative to the robot's center. */
  @Logged(name = "Robot To Camera Transform")
  public final Transform3d robotToCam;

  /** Maximum allowed distance for single tag estimates. */
  @Logged(name = "Single Tag Max Distance")
  public final double singleTagMaxDistance;

  /** Maximum allowed distance for multi-tag estimates. */
  @Logged(name = "Multi-Tag Max Distance")
  public final double multiTagMaxDistance;

  /** A std dev large enough that the pose estimator effectively ignores that component. */
  public static final double IGNORED_STD_DEV = 999999999;

  /**
   * Whether this camera's heading is always ignored (theta std devs super high). Off by default:
   * Swerve's heading gate decides when vision may correct heading. Turn on for a camera whose
   * heading can't be trusted at all.
   */
  @Logged(name = "Ignore Theta Estimate")
  public boolean ignoreThetaEstimate = false;

  private final PhotonCamera _camera;
  private final PhotonCameraSim _cameraSim;

  private final PhotonPoseEstimator _poseEstimator;

  // new estimates from last update call
  private final List<VisionPoseEstimate> _newEstimates = new ArrayList<>();

  private final String _estimateLogPath;

  private final Function<Double, Rotation2d> _gyroAtTime;

  private final TunableBoolean _hdr;
  private int _requestedPipeline = -1; // -1 until HDR first requests one
  private double _lastValidTimestamp = -1;

  /** Constants for a single vision pose estimator camera. */
  public record VisionPoseEstimatorConstants(
      /** The NT name of the camera. */
      String camName,

      /** The robot to camera transform. */
      Transform3d robotToCam,

      /** The camera's std devs scaler. */
      double cameraStdDevsScaler,

      /** Maximum allowed distance for single tag estimates. */
      double singleTagMaxDistance,

      /** Maximum allowed distance for multi-tag estimates. */
      double multiTagMaxDistance) {}

  // public record SingleTagEstimate(
  //     /** The pose calculated from the trig estimation. */
  //     Pose3d pose,

  //     /** The detected tag id. */
  //     int tag,

  //     /** The timestamp of when the frame was made. */
  //     double timestamp,

  //     /** The distance from this tag. */
  //     double distance) {}

  /** Represents a single vision pose estimate. */
  public record VisionPoseEstimate(
      /** The disambiguated pose to add into the estimator. */
      Pose3d pose,

      /** The timestamp of when the frame was taken (-1 when no tags). */
      double timestamp,

      /** The ambiguity of this measurement (-1 when no tags or when multi-tag). */
      double ambiguity,

      /** Alternate pose during single-tag measurements that arises from ambiguity. */
      Pose3d altPose,

      /** The detected tag ids in this measurement. */
      int[] detectedTags,

      /** The array of SingleTagEstimtes recived from trig calculations */
      // SingleTagEstimate[] singleTagEstimates,

      /** The average distance from the tag(s) in 3D space (-1 when no tags). */
      double avgTagDistance,

      /**
       * The [xMeters, yMeters, thetaRadians] noise standard deviations of this pose estimate ([-1,
       * -1, -1] when no tags or invalid).
       */
      double[] stdDevs,

      /** Whether this estimate passed the filter or not. */
      boolean isValid) {

    /**
     * Used for sorting a list of vision pose estimates, first the timestamps are sorted (from
     * smallest to highest), then the standard deviations at the same timestamp are sorted if
     * necessary.
     */
    public static final Comparator<VisionPoseEstimate> sorter =
        Comparator.comparing(
                VisionPoseEstimate::timestamp,
                (t1, t2) -> {
                  if (t1 > t2) return 1;
                  if (t1 < t2) return -1;
                  return 0;
                })
            .thenComparing(
                // this only happens when measurements land on the same timestamp, they need to be
                // sorted by decreasing std devs
                // this is further explained on the 3rd bullet point here:
                // https://www.chiefdelphi.com/t/frc-6328-mechanical-advantage-2023-build-thread/420691/36
                VisionPoseEstimate::stdDevs,
                (s1, s2) -> {
                  return -Double.compare(
                      // compare total s1 std devs to total s2 std devs
                      // if s1 (total) is greater than s2 (total), that actually means that we want
                      // s2 to come
                      // after s1 in the sorted array, which is why the negative symbol is needed
                      s1[0] + s1[1] + s1[2], s2[0] + s2[1] + s2[2]);
                });
  }

  /**
   * Builds a new vision pose estimator from a single camera constants. NT instance is set to
   * default, and the field layout is set to whatever is in the constants file.
   */
  public static VisionPoseEstimator buildFromConstants(
      VisionPoseEstimatorConstants camConstants, Function<Double, Rotation2d> gyroAtTime) {
    return buildFromConstants(
        camConstants, NetworkTableInstance.getDefault(), FieldConstants.field, gyroAtTime);
  }

  /**
   * Builds a new vision pose estimator from a single camera constants. NT instance must be
   * configured, and the field layout must be configured (use this for unit tests).
   */
  public static VisionPoseEstimator buildFromConstants(
      VisionPoseEstimatorConstants camConstants,
      NetworkTableInstance ntInst,
      Field fieldLayout,
      Function<Double, Rotation2d> gyroAtTime) {
    return new VisionPoseEstimator(
        camConstants.camName,
        camConstants.robotToCam,
        camConstants.singleTagMaxDistance,
        camConstants.multiTagMaxDistance,
        camConstants.cameraStdDevsScaler,
        ntInst,
        fieldLayout,
        gyroAtTime);
  }

  /** Creates a new VisionPoseEstimator. */
  public VisionPoseEstimator(
      String camName,
      Transform3d robotToCam,
      double singleTagMaxDistance,
      double multiTagMaxDistance,
      double cameraStdDevsScaler,
      NetworkTableInstance ntInst,
      Field fieldLayout,
      Function<Double, Rotation2d> gyroAtTime) {
    this.camName = camName;
    this.robotToCam = robotToCam;
    this.cameraStdDevsScaler = cameraStdDevsScaler;
    this.singleTagMaxDistance = singleTagMaxDistance;
    this.multiTagMaxDistance = multiTagMaxDistance;

    _camera = new PhotonCamera(ntInst, camName);

    _poseEstimator = new PhotonPoseEstimator(fieldLayout, robotToCam);

    _estimateLogPath = "Swerve/" + camName + "/Estimate/";

    _gyroAtTime = gyroAtTime;

    _hdr = DogLog.tunable("Vision/" + camName + "/HDR", false);

    FaultLogger.register(_camera);

    if (Robot.isSimulation()) {
      var cameraProps = new SimCameraProperties();

      cameraProps.setCalibError(0.01, 0.001);

      // a real coprocessor solves multi-tag against the raw blue-origin layout, which
      // estimateCoprocMultiTagPose then converts to our origin; give the sim that same layout
      var coprocLayout =
          new Field(
              fieldLayout.name,
              fieldLayout.season,
              fieldLayout.game,
              null,
              fieldLayout.getFieldLength(),
              fieldLayout.getFieldWidth(),
              fieldLayout.program,
              fieldLayout.getTags());

      _cameraSim = new PhotonCameraSim(_camera, cameraProps, coprocLayout);
    } else {
      _cameraSim = null;
    }
  }

  /**
   * Returns the camera simulation to add into the vision system simulation. This is null in real
   * life testing.
   */
  public PhotonCameraSim getCameraSim() {
    return _cameraSim;
  }

  /**
   * Returns an array of the new estimates since the last {@link #update} call. This should be used
   * for the wpilib pose estimator.
   */
  public List<VisionPoseEstimate> getNewEstimates() {
    return _newEstimates;
  }

  // appends a new estimate to the log file
  private void logNewEstimate(VisionPoseEstimate estimate) {
    DogLog.log(_estimateLogPath + "Pose", estimate.pose);
    DogLog.log(_estimateLogPath + "Timestamp", estimate.timestamp);
    DogLog.log(_estimateLogPath + "Ambiguity", estimate.ambiguity);
    DogLog.log(_estimateLogPath + "Alternate Pose", estimate.altPose);
    DogLog.log(_estimateLogPath + "Detected Tags", estimate.detectedTags);
    // DogLog.log(
    //     _estimateLogPath + "Single Tag Trig Estimates",
    //     Arrays.stream(estimate.singleTagEstimates).map(e -> e.pose).toArray(Pose3d[]::new));
    DogLog.log(_estimateLogPath + "Average Tag Distance", estimate.avgTagDistance);
    DogLog.log(_estimateLogPath + "Std Devs", estimate.stdDevs);
    DogLog.log(_estimateLogPath + "Is Valid", estimate.isValid);
  }

  /** Gives a single tag estimate using trig. */
  // private SingleTagEstimate getSingleTagEstimate(
  //     PhotonTrackedTarget target, Rotation2d gyroHeading, double timestamp) {
  //   Translation2d camToTagVector =
  //       new Translation3d(
  //               target.getBestCameraToTarget().getTranslation().getNorm(),
  //               new Rotation3d(
  //                   0, -Math.toRadians(target.getPitch()), -Math.toRadians(target.getYaw())))
  //           .rotateBy(robotToCam.getRotation())
  //           .toTranslation2d()
  //           .rotateBy(gyroHeading);

  //   var tagPose = FieldConstants.field.getTagPose(target.getFiducialId()).get().toPose2d();

  //   Translation2d fieldToCameraTranslation =
  //       tagPose.getTranslation().plus(camToTagVector.unaryMinus());

  //   Translation2d camToRobotTranslation =
  //       robotToCam.getTranslation().toTranslation2d().unaryMinus().rotateBy(gyroHeading);

  //   Pose2d robotPose =
  //       new Pose2d(fieldToCameraTranslation.plus(camToRobotTranslation), gyroHeading);

  //   return new SingleTagEstimate(
  //       new Pose3d(robotPose),
  //       target.getFiducialId(),
  //       timestamp,
  //       robotPose.getTranslation().getDistance(tagPose.getTranslation()));
  // }

  /**
   * Processes a given {@link EstimatedRobotPose}, converting it into a filtered {@link
   * VisionPoseEstimate} with calculated measurement standard deviations.
   *
   * @param estimate The photon vision estimate.
   * @param targetsUsed The targets that were actually used in the solve.
   * @param gyroHeading The gyro heading at the given estimate timestamp (necessary for
   *     disambiguation).
   * @return A new vision pose estimate.
   */
  private VisionPoseEstimate processEstimate(
      EstimatedRobotPose estimate, List<PhotonTrackedTarget> targetsUsed, Rotation2d gyroHeading) {
    // estimate properties
    Pose3d estimatedPose = estimate.estimatedPose;
    Pose3d altPose = estimatedPose;
    double timestamp = estimate.timestampSeconds;
    double ambiguity = -1;
    int tagAmount = targetsUsed.size();
    int[] detectedTags = new int[tagAmount];
    // SingleTagEstimate[] singleTagEstimates = new SingleTagEstimate[tagAmount];
    double avgTagDistance = 0;

    // ---- DISAMBIGUATE (if single-tag) ----
    // disambiguate poses using gyro measurement (only necessary for a single tag)
    if (tagAmount == 1) {
      var target = targetsUsed.get(0);
      int tagId = target.getFiducialId();
      Pose3d tagPose = _poseEstimator.getFieldTags().getTagPose(tagId).get();

      ambiguity = target.getPoseAmbiguity();

      Pose3d betterReprojPose = tagPose.transformBy(target.getBestCameraToTarget().inverse());
      Pose3d worseReprojPose = tagPose.transformBy(target.getAlternateCameraToTarget().inverse());

      var robotToCamInverse = robotToCam.inverse();

      betterReprojPose = betterReprojPose.transformBy(robotToCamInverse);
      worseReprojPose = worseReprojPose.transformBy(robotToCamInverse);

      // trig solve only disambiguates; final pose stays the full 3D PnP pose
      if (betterReprojPose
              .getTranslation()
              .toTranslation2d()
              .getDistance(estimate.estimatedPose.getTranslation().toTranslation2d())
          < worseReprojPose
              .getTranslation()
              .toTranslation2d()
              .getDistance(estimate.estimatedPose.getTranslation().toTranslation2d())) {
        estimatedPose = betterReprojPose;
        altPose = worseReprojPose;
      } else {
        estimatedPose = worseReprojPose;
        altPose = betterReprojPose;
      }
    }

    logRotationDiff(
        estimatedPose.transformBy(robotToCam), new Rotation3d(0, 0, gyroHeading.getRadians()));

    // ---- FILTER ----
    // get tag distance
    for (int i = 0; i < tagAmount; i++) {
      PhotonTrackedTarget target = targetsUsed.get(i);

      int tagId = target.getFiducialId();
      Pose3d tagPose = _poseEstimator.getFieldTags().getTagPose(tagId).get();

      // singleTagEstimates[i] = getSingleTagEstimate(target, gyroHeading, timestamp);

      detectedTags[i] = tagId;
      avgTagDistance += tagPose.getTranslation().getDistance(estimatedPose.getTranslation());
    }

    avgTagDistance /= tagAmount;

    return buildEstimate(
        estimatedPose,
        altPose,
        timestamp,
        ambiguity,
        detectedTags,
        avgTagDistance,
        _poseEstimator.getFieldTags(),
        singleTagMaxDistance,
        multiTagMaxDistance,
        cameraStdDevsScaler,
        ignoreThetaEstimate);
  }

  /**
   * Filters a solved pose and computes its std devs. Every camera kind (PhotonVision, Limelight)
   * goes through here so their estimates are judged the same way.
   */
  static VisionPoseEstimate buildEstimate(
      Pose3d pose,
      Pose3d altPose,
      double timestamp,
      double ambiguity,
      int[] detectedTags,
      double avgTagDistance,
      Field field,
      double singleTagMaxDistance,
      double multiTagMaxDistance,
      double cameraStdDevsScaler,
      boolean ignoreThetaEstimate) {
    int tagAmount = detectedTags.length;
    double[] stdDevs = new double[] {-1, -1, -1};

    // ---- FILTER ----
    boolean badAmbiguity = ambiguity >= VisionConstants.ambiguityThreshold;

    boolean outOfBounds =
        (Math.abs(pose.getX()) > field.getFieldLength() / 2 + VisionConstants.xBoundMargin
            || Math.abs(pose.getY()) > field.getFieldWidth() / 2 + VisionConstants.yBoundMargin
            || pose.getZ() < -VisionConstants.zBoundMargin
            || pose.getZ() > VisionConstants.zBoundMargin);

    boolean tooFar =
        tagAmount == 1
            ? avgTagDistance > singleTagMaxDistance
            : avgTagDistance > multiTagMaxDistance;

    boolean isValid = !(badAmbiguity || outOfBounds || tooFar);

    // ---- STD DEVS CALCULATION ----
    if (isValid) {
      double tagAmountStdDevsScaler = tagAmount == 1 ? VisionConstants.singleTagStdDevsScaler : 1;
      double base = Math.pow(avgTagDistance, 2) * tagAmountStdDevsScaler * cameraStdDevsScaler;

      stdDevs[0] = base * VisionConstants.translationStdDevsScaler;
      stdDevs[1] = base * VisionConstants.translationStdDevsScaler;
      stdDevs[2] =
          ignoreThetaEstimate ? IGNORED_STD_DEV : base * VisionConstants.thetaStdDevsScaler;
    }

    return new VisionPoseEstimate(
        pose, timestamp, ambiguity, altPose, detectedTags, avgTagDistance, stdDevs, isValid);
  }

  /**
   * 4481 Rembrandts Log the difference between the camera rotation entered in constants and the
   * camera rotation measured by the vision system. A positive error means that the camera rotation
   * needs to be reduced in constants.
   *
   * @param fieldSpaceCameraPose The detected pose of the camera in field space
   * @param robotRotation Rotation of the robot
   */
  private void logRotationDiff(Pose3d fieldSpaceCameraPose, Rotation3d robotRotation) {
    Rotation3d rotation = fieldSpaceCameraPose.getRotation();
    Rotation3d cameraRotation = this.robotToCam.getRotation();
    double cameraYaw = robotRotation.getZ() + cameraRotation.getZ();
    DogLog.log(
        "Vision/Camera Rotation Error/" + this.camName + "/x (roll, deg)",
        cameraRotation.getMeasureX().minus(rotation.getMeasureX()).in(Degrees));
    DogLog.log(
        "Vision/Camera Rotation Error/" + this.camName + "/y (pitch, deg)",
        cameraRotation.getMeasureY().minus(rotation.getMeasureY()).in(Degrees));
    DogLog.log(
        "Vision/Camera Rotation Error/" + this.camName + "/z (yaw, deg)",
        Math.toDegrees(MathUtil.angleModulus(cameraYaw - rotation.getZ())));
  }

  /** Reads from the camera and generates an array of new latest {@link VisionPoseEstimate}(s). */
  public void update() {
    DogLog.log("Is " + camName + " Connected", _camera.isConnected());

    int pipeline =
        hdrPipelineRequest(_hdr.get(), Timer.getMonotonicTimestamp(), _requestedPipeline);
    if (pipeline != -1) {
      _camera.setPipelineIndex(pipeline);
      _requestedPipeline = pipeline;
    }
    // 1156 saw PhotonVision take 0.5-10 s to follow a pipeline request; compare these two
    DogLog.log("Vision/" + camName + "/Requested Pipeline", _requestedPipeline);
    DogLog.log("Vision/" + camName + "/Actual Pipeline", _camera.getPipelineIndex());

    _newEstimates.clear(); // reset new estimates

    var results = _camera.getAllUnreadResults();

    for (var result : results) {
      double t = result.getTimestampSeconds();
      var gyro = _gyroAtTime.apply(t);
      _poseEstimator.addHeadingData(t, gyro);

      var est = _poseEstimator.estimateCoprocMultiTagPose(result);
      if (est.isEmpty()) est = _poseEstimator.estimatePnpDistanceTrigSolvePose(result);
      if (est.isEmpty()) continue;

      // photon 2026 reports every visible tag as used; keep only the solve's tags (bug found by
      // 340)
      boolean multiTag = est.get().strategy == PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR;
      var idsUsed = multiTag ? result.getMultiTagResult().get().fiducialIDsUsed : null;
      List<PhotonTrackedTarget> targetsUsed =
          multiTag
              ? result.getTargets().stream()
                  .filter(tgt -> idsUsed.contains((short) tgt.getFiducialId()))
                  .toList()
              : List.of(result.getBestTarget());

      // coprocessor layout may differ from ours: processEstimate would throw / divide by zero
      if (targetsUsed.isEmpty()
          || targetsUsed.stream()
              .anyMatch(
                  tgt -> _poseEstimator.getFieldTags().getTagPose(tgt.getFiducialId()).isEmpty()))
        continue;

      var newEstimate = processEstimate(est.get(), targetsUsed, gyro);
      _newEstimates.add(newEstimate);

      logNewEstimate(newEstimate);
      _lastValidTimestamp = logValidPoseInterval(camName, newEstimate, _lastValidTimestamp);
    }
  }

  /**
   * The pipeline to request this loop, or -1 to leave the camera alone. With HDR on it alternates
   * the shade and sun pipelines every {@link VisionConstants#hdrSwitchPeriod}; turning HDR off
   * returns to the shade pipeline once. Shared by every camera kind.
   */
  static int hdrPipelineRequest(boolean hdr, double nowSeconds, int lastRequested) {
    int wanted;
    if (hdr) {
      long period = (long) (nowSeconds / VisionConstants.hdrSwitchPeriod.in(Seconds));
      wanted = period % 2 == 0 ? VisionConstants.shadePipeline : VisionConstants.sunPipeline;
    } else if (lastRequested != -1) {
      wanted = VisionConstants.shadePipeline;
    } else {
      return -1;
    }
    return wanted == lastRequested ? -1 : wanted;
  }

  /**
   * Logs the time between this camera's valid poses (the HDR test's number) and returns the new
   * last-valid timestamp. Shared by every camera kind.
   */
  static double logValidPoseInterval(
      String camName, VisionPoseEstimate estimate, double lastValidTimestamp) {
    if (!estimate.isValid()) return lastValidTimestamp;

    if (lastValidTimestamp >= 0) {
      DogLog.log(
          "Vision/" + camName + "/Valid Pose Interval (s)",
          estimate.timestamp() - lastValidTimestamp);
    }
    return estimate.timestamp();
  }

  @Override
  public void close() {
    _camera.close();
    _cameraSim.close();
  }
}
