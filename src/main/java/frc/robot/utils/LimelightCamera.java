package frc.robot.utils;

import static com.limelightvision.PoseEstimateConfig.*;

import com.limelightvision.FiducialTarget;
import com.limelightvision.Limelight;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateType;
import dev.doglog.DogLog;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable.FaultType;
import frc.robot.utils.VisionPoseEstimator.VisionPoseEstimate;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;
import org.wpilib.tunable.TunableBoolean;

/**
 * Pose estimation from one Limelight, through the LimelightLib 2 vendordep. Produces the same
 * {@link VisionPoseEstimate}s as {@link VisionPoseEstimator}, judged by the same filter, so Swerve
 * treats both camera kinds alike.
 *
 * <p>With 2+ tags it uses MegaTag1, which solves heading on its own. Otherwise it uses MegaTag2,
 * whose heading is the gyro heading we send it, so its theta std dev is always ignored. Swerve's
 * heading gate then only has to check for 2+ tags.
 */
public class LimelightCamera implements AutoCloseable {
  /** Constants for one Limelight. Its pose on the robot is set in the Limelight web UI. */
  public record LimelightCameraConstants(
      /** The Limelight's NT name, e.g. "limelight-front". */
      String name,

      /** The camera's std devs scaler. */
      double cameraStdDevsScaler,

      /** Maximum allowed distance for single tag estimates. */
      double singleTagMaxDistance,

      /** Maximum allowed distance for multi-tag estimates. */
      double multiTagMaxDistance) {}

  // frames the camera couldn't produce a usable pose for; quality checks (ambiguity, distance,
  // bounds) are left to our own filter, as for PhotonVision
  private static final int BROKEN_FRAME =
      REJECT_DECODE_ERROR
          | REJECT_NONFINITE
          | REJECT_NO_TIMESTAMP
          | REJECT_MISSING_POSE
          | REJECT_BAD_METADATA
          | REJECT_NO_FIELDED_TAGS
          | REJECT_STALE;

  public final String name;

  private final LimelightCameraConstants _constants;
  private final Field _field;
  // where the field's origin sits in the blue-wall frame the Limelight reports in
  private final Pose2d _origin;

  private final Limelight _limelight;

  private final TunableBoolean _hdr;
  private int _requestedPipeline = -1;

  private final List<VisionPoseEstimate> _newEstimates = new ArrayList<>();

  private double _lastValidTimestamp = -1;

  public LimelightCamera(LimelightCameraConstants constants, Field field) {
    name = constants.name();
    _constants = constants;
    _field = field;
    _origin = field.getOrigin().toPose2d();

    _limelight = new Limelight(name);

    _hdr = DogLog.tunable("Vision/" + name + "/HDR", false);

    FaultLogger.register(
        () -> !_limelight.isConnected(), "Limelight " + name + "- Disconnected.", FaultType.ERROR);
  }

  /** The new estimates since the last {@link #update} call. */
  public List<VisionPoseEstimate> getNewEstimates() {
    return _newEstimates;
  }

  /**
   * Reads every frame since the last call.
   *
   * @param heading The robot's current heading (field frame), for MegaTag2.
   * @param yawRate The robot's yaw rate in radians per second, for MegaTag2.
   */
  public void update(Rotation2d heading, double yawRate) {
    _newEstimates.clear();

    double now = Timer.getMonotonicTimestamp();

    DogLog.log("Is " + name + " Connected", _limelight.isConnected());

    int pipeline = VisionPoseEstimator.hdrPipelineRequest(_hdr.get(), now, _requestedPipeline);
    if (pipeline != -1) {
      _limelight.setPipelineIndex(pipeline);
      _requestedPipeline = pipeline;
    }
    DogLog.log("Vision/" + name + "/Requested Pipeline", _requestedPipeline);
    DogLog.log("Vision/" + name + "/Actual Pipeline", _limelight.getCurrentPipelineIndex());

    // MegaTag2 wants yaw in the blue-wall frame, in degrees; ours is relative to the field's
    // (Center/Red) origin, so add the origin's rotation back
    var blueYaw = heading.plus(_origin.getRotation());
    _limelight.setRobotOrientation(blueYaw.getDegrees(), Math.toDegrees(yawRate), 0, 0, 0, 0, true);

    for (LimelightResults frame : _limelight.readResultsQueue()) {
      var mt1 = _limelight.getPoseEstimate(PoseEstimateType.MT1_WPIBLUE, frame);
      var est =
          mt1.fieldedTagCount >= 2
              ? mt1
              : _limelight.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE, frame);

      var estimate = toEstimate(est);
      if (estimate == null) continue;

      _newEstimates.add(estimate);

      // the estimate is stamped in the NT timebase and Swerve treats it as HAL monotonic time; on
      // hardware this should read small and positive (about the camera latency)
      DogLog.log("Vision/" + name + "/Estimate Age (s)", now - estimate.timestamp());
      DogLog.log("Vision/" + name + "/Estimate/Pose", estimate.pose());
      DogLog.log("Vision/" + name + "/Estimate/Detected Tags", estimate.detectedTags());
      DogLog.log("Vision/" + name + "/Estimate/Std Devs", estimate.stdDevs());
      DogLog.log("Vision/" + name + "/Estimate/Is Valid", estimate.isValid());

      _lastValidTimestamp =
          VisionPoseEstimator.logValidPoseInterval(name, estimate, _lastValidTimestamp);
    }
  }

  // our estimate from a LimelightLib one; null when the frame was broken or saw no fielded tags
  private VisionPoseEstimate toEstimate(PoseEstimate est) {
    if ((est.rejectionFlags & BROKEN_FRAME) != 0) return null;

    FiducialTarget[] tags = est.getFieldedFiducials();
    return toEstimate(
        est.pose,
        est.timestampSeconds,
        Arrays.stream(tags).mapToInt(t -> t.fiducialId).toArray(),
        tags.length == 1 ? tags[0].ambiguity : -1,
        est.avgTagDistanceMeters,
        est.isMT2());
  }

  /**
   * Builds our estimate from a blue-wall-frame pose. Null when no tags were used.
   *
   * @param megaTag2 MegaTag2's heading is the gyro heading we sent it, so it's always ignored.
   */
  VisionPoseEstimate toEstimate(
      Pose2d bluePose,
      double timestamp,
      int[] tagIds,
      double ambiguity,
      double avgTagDistance,
      boolean megaTag2) {
    if (tagIds.length == 0) return null;

    // the Limelight reports in the blue-wall frame; express it relative to the field's origin
    var pose = new Pose3d(bluePose.relativeTo(_origin));

    return VisionPoseEstimator.buildEstimate(
        pose,
        pose,
        timestamp,
        ambiguity,
        tagIds,
        avgTagDistance,
        _field,
        _constants.singleTagMaxDistance(),
        _constants.multiTagMaxDistance(),
        _constants.cameraStdDevsScaler(),
        megaTag2);
  }

  @Override
  public void close() {
    _limelight.close();
  }
}
