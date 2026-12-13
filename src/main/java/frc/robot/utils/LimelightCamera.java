package frc.robot.utils;

import dev.doglog.DogLog;
import frc.lib.LimelightHelpers;
import frc.lib.LimelightHelpers.PoseEstimate;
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
 * Pose estimation from one Limelight. Produces the same {@link VisionPoseEstimate}s as {@link
 * VisionPoseEstimator}, judged by the same filter, so Swerve treats both camera kinds alike.
 *
 * <p>With 2+ tags it uses MegaTag1, which solves heading on its own. Otherwise it uses MegaTag2,
 * whose heading is the gyro heading we send it, so its theta std dev is always ignored. Swerve's
 * heading gate then only has to check for 2+ tags.
 */
public class LimelightCamera {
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

  // a Limelight bumps its heartbeat every frame; no bump for this long counts as unplugged
  private static final double heartbeatTimeout = 0.5;

  public final String name;

  private final LimelightCameraConstants _constants;
  private final Field _field;
  // where the field's origin sits in the blue-wall frame Limelight reports in
  private final Pose2d _origin;

  private final TunableBoolean _hdr;
  private int _requestedPipeline = -1;

  private final List<VisionPoseEstimate> _newEstimates = new ArrayList<>();

  // LimelightHelpers returns the latest frame, which may be one already read
  private double _lastTimestamp = -1;
  private double _lastValidTimestamp = -1;

  // NaN until the first read, so a Limelight that never publishes never counts as connected
  private double _lastHeartbeat = Double.NaN;
  private double _lastHeartbeatChange = Double.NEGATIVE_INFINITY;
  private boolean _connected = false;

  public LimelightCamera(LimelightCameraConstants constants, Field field) {
    name = constants.name();
    _constants = constants;
    _field = field;
    _origin = field.getOrigin().toPose2d();

    _hdr = DogLog.tunable("Vision/" + name + "/HDR", false);

    FaultLogger.register(
        () -> !_connected, "Limelight " + name + "- Disconnected.", FaultType.ERROR);
  }

  /** The new estimates since the last {@link #update} call. */
  public List<VisionPoseEstimate> getNewEstimates() {
    return _newEstimates;
  }

  /**
   * Reads the latest frame.
   *
   * @param heading The robot's current heading (robot frame), for MegaTag2.
   * @param yawRate The robot's yaw rate in radians per second, for MegaTag2.
   */
  public void update(Rotation2d heading, double yawRate) {
    _newEstimates.clear();

    double now = Timer.getMonotonicTimestamp();

    double heartbeat = LimelightHelpers.getHeartbeat(name);
    // the first read only seeds: an unplugged camera reads 0 forever, which isn't a heartbeat
    if (!Double.isNaN(_lastHeartbeat) && heartbeat != _lastHeartbeat) _lastHeartbeatChange = now;
    _lastHeartbeat = heartbeat;
    _connected = now - _lastHeartbeatChange < heartbeatTimeout;
    DogLog.log("Is " + name + " Connected", _connected);

    int pipeline = VisionPoseEstimator.hdrPipelineRequest(_hdr.get(), now, _requestedPipeline);
    if (pipeline != -1) {
      LimelightHelpers.setPipelineIndex(name, pipeline);
      _requestedPipeline = pipeline;
    }
    DogLog.log("Vision/" + name + "/Requested Pipeline", _requestedPipeline);
    DogLog.log(
        "Vision/" + name + "/Actual Pipeline", LimelightHelpers.getCurrentPipelineIndex(name));

    // MegaTag2 wants yaw in Limelight's blue-wall frame, in degrees; ours is relative to the
    // field's (Center/Red) origin, so add the origin's rotation back
    var blueYaw = heading.plus(_origin.getRotation());
    LimelightHelpers.SetRobotOrientation(
        name, blueYaw.getDegrees(), Math.toDegrees(yawRate), 0, 0, 0, 0);

    var estimate = toEstimate(LimelightHelpers.getBotPoseEstimate_wpiBlue(name));
    if (estimate == null || estimate.detectedTags().length < 2) {
      estimate = toEstimate(LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(name));
    }
    if (estimate == null || estimate.timestamp() <= _lastTimestamp) return;

    _lastTimestamp = estimate.timestamp();
    _newEstimates.add(estimate);

    // LimelightHelpers stamps frames in NT server time and Swerve treats them as HAL monotonic
    // time; on hardware this should read small and positive (about the camera latency)
    DogLog.log("Vision/" + name + "/Estimate Age (s)", now - estimate.timestamp());
    DogLog.log("Vision/" + name + "/Estimate/Pose", estimate.pose());
    DogLog.log("Vision/" + name + "/Estimate/Detected Tags", estimate.detectedTags());
    DogLog.log("Vision/" + name + "/Estimate/Std Devs", estimate.stdDevs());
    DogLog.log("Vision/" + name + "/Estimate/Is Valid", estimate.isValid());

    _lastValidTimestamp =
        VisionPoseEstimator.logValidPoseInterval(name, estimate, _lastValidTimestamp);
  }

  // converts a blue-frame Limelight estimate into ours; null when it saw no usable tags
  VisionPoseEstimate toEstimate(PoseEstimate est) {
    // rawFiducials is empty when its array didn't match tagCount, so tag ids would be unknown
    if (est == null || est.tagCount == 0 || est.rawFiducials.length != est.tagCount) return null;

    // botpose_wpiblue is in the blue-wall frame; express it relative to the field's origin
    var pose = new Pose3d(est.pose.relativeTo(_origin));
    int[] tags = Arrays.stream(est.rawFiducials).mapToInt(f -> f.id).toArray();
    double ambiguity = est.tagCount == 1 ? est.rawFiducials[0].ambiguity : -1;

    return VisionPoseEstimator.buildEstimate(
        pose,
        pose,
        est.timestampSeconds,
        ambiguity,
        tags,
        est.avgTagDist,
        _field,
        _constants.singleTagMaxDistance(),
        _constants.multiTagMaxDistance(),
        _constants.cameraStdDevsScaler(),
        // MegaTag2's heading is the gyro heading we sent it, whatever its tag count
        est.isMegaTag2);
  }
}
