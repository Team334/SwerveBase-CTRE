package frc.robot.utils;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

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
    reset(_camera);
  }

  @Test
  void blueFramePoseConvertsToRobotFrame() {
    // 1 m toward the red wall from field center, facing the red wall
    var est =
        _camera.toEstimate(
            new Pose2d(L / 2 + 1, W / 2, Rotation2d.ZERO), 1.5, new int[] {1, 2}, -1, 2, false);

    assertNotNull(est);
    assertEquals(-1, est.pose().getX(), 1e-9);
    assertEquals(0, est.pose().getY(), 1e-9);
    assertEquals(180, Math.abs(est.pose().toPose2d().getRotation().getDegrees()), 1e-9);
    assertArrayEquals(new int[] {1, 2}, est.detectedTags());
    assertEquals(1.5, est.timestamp());
    assertTrue(est.isValid());
  }

  @Test
  void megaTag2NeverCarriesHeading() {
    // MegaTag2's heading is our own gyro, even when it sees 2+ tags
    var est =
        _camera.toEstimate(
            new Pose2d(L / 2 + 1, W / 2, Rotation2d.ZERO), 1.5, new int[] {1, 2}, -1, 2, true);

    assertTrue(est.isValid());
    assertEquals(VisionPoseEstimator.IGNORED_STD_DEV, est.stdDevs()[2]);
  }

  @Test
  void ambiguousSingleTagIsRejected() {
    var est =
        _camera.toEstimate(
            new Pose2d(L / 2, W / 2, Rotation2d.ZERO),
            1.5,
            new int[] {1},
            VisionConstants.ambiguityThreshold + 0.1,
            2,
            false);

    assertNotNull(est);
    assertFalse(est.isValid());
  }

  @Test
  void noTagsGiveNoEstimate() {
    assertNull(_camera.toEstimate(Pose2d.ZERO, 1.5, new int[0], -1, 0, false));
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
