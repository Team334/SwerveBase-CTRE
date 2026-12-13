package frc.robot.utils;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import frc.lib.LimelightHelpers.PoseEstimate;
import frc.lib.LimelightHelpers.RawFiducial;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.utils.LimelightCamera.LimelightCameraConstants;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class LimelightCameraTest {
  private static final double L = FieldConstants.field.getFieldLength();
  private static final double W = FieldConstants.field.getFieldWidth();

  private LimelightCamera _camera;

  @BeforeEach
  public void setup() {
    setupTests();
    _camera =
        new LimelightCamera(
            new LimelightCameraConstants("limelight-test", 1, 4, 6), FieldConstants.field);
  }

  @AfterEach
  public void close() {
    reset();
  }

  private static RawFiducial tag(int id, double ambiguity) {
    return new RawFiducial(id, 0, 0, 0, 2, 2, ambiguity);
  }

  private static PoseEstimate blueEstimate(Pose2d bluePose, RawFiducial... tags) {
    return new PoseEstimate(bluePose, 1.5, 20, tags.length, 0, 2, 0, tags, false);
  }

  @Test
  void blueFramePoseIsUsedAsIs() {
    // the robot works in the blue-wall frame too, so botpose_wpiblue needs no conversion
    var est =
        _camera.toEstimate(
            blueEstimate(new Pose2d(L / 2 + 1, W / 2, Rotation2d.ZERO), tag(1, 0), tag(2, 0)));

    assertNotNull(est);
    assertEquals(L / 2 + 1, est.pose().getX(), 1e-9);
    assertEquals(W / 2, est.pose().getY(), 1e-9);
    assertEquals(0, est.pose().toPose2d().getRotation().getDegrees(), 1e-9);
    assertArrayEquals(new int[] {1, 2}, est.detectedTags());
    assertEquals(1.5, est.timestamp());
    assertTrue(est.isValid());
  }

  @Test
  void megaTag2NeverCarriesHeading() {
    // MegaTag2's heading is our own gyro, even when it sees 2+ tags
    var mt2 =
        new PoseEstimate(
            new Pose2d(L / 2 + 1, W / 2, Rotation2d.ZERO),
            1.5,
            20,
            2,
            0,
            2,
            0,
            new RawFiducial[] {tag(1, 0), tag(2, 0)},
            true);
    var est = _camera.toEstimate(mt2);

    assertTrue(est.isValid());
    assertEquals(VisionPoseEstimator.IGNORED_STD_DEV, est.stdDevs()[2]);
  }

  @Test
  void ambiguousSingleTagIsRejected() {
    var est =
        _camera.toEstimate(
            blueEstimate(
                new Pose2d(L / 2, W / 2, Rotation2d.ZERO),
                tag(1, VisionConstants.ambiguityThreshold + 0.1)));

    assertNotNull(est);
    assertFalse(est.isValid());
  }

  @Test
  void noTagsOrUnknownIdsGiveNoEstimate() {
    assertNull(_camera.toEstimate(new PoseEstimate()));

    // tagCount says 2 but the per-tag array didn't parse
    var mismatched = new PoseEstimate(Pose2d.ZERO, 1, 20, 2, 0, 2, 0, new RawFiducial[0], false);
    assertNull(_camera.toEstimate(mismatched));
  }

  @Test
  void hdrAlternatesAndReturnsToShade() {
    double period = VisionConstants.hdrSwitchPeriod.in(org.wpilib.units.Units.Seconds);
    int shade = VisionConstants.shadePipeline;
    int sun = VisionConstants.sunPipeline;

    // HDR never turned on: leave the camera alone
    assertEquals(-1, VisionPoseEstimator.hdrPipelineRequest(false, 0, -1));

    assertEquals(shade, VisionPoseEstimator.hdrPipelineRequest(true, 0.1 * period, -1));
    assertEquals(-1, VisionPoseEstimator.hdrPipelineRequest(true, 0.5 * period, shade));
    assertEquals(sun, VisionPoseEstimator.hdrPipelineRequest(true, 1.1 * period, shade));
    assertEquals(shade, VisionPoseEstimator.hdrPipelineRequest(true, 2.1 * period, sun));

    // turning HDR off goes back to shade once, then stops requesting
    assertEquals(shade, VisionPoseEstimator.hdrPipelineRequest(false, 3.1 * period, sun));
    assertEquals(-1, VisionPoseEstimator.hdrPipelineRequest(false, 3.2 * period, shade));
  }
}
