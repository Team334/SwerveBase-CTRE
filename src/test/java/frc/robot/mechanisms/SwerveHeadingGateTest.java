package frc.robot.mechanisms;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.utils.VisionPoseEstimator.VisionPoseEstimate;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.kinematics.ChassisVelocities;

public class SwerveHeadingGateTest {
  private static final ChassisVelocities still = new ChassisVelocities();

  private static VisionPoseEstimate estimate(int... tags) {
    return new VisionPoseEstimate(
        Pose3d.ZERO, 0, -1, Pose3d.ZERO, tags, 1, new double[] {1, 1, 1}, true);
  }

  @Test
  void singleTagNeverCorrectsHeading() {
    assertFalse(Swerve.visionMayCorrectHeading(estimate(1), true, still, still));
  }

  @Test
  void multiTagCorrectsHeadingWhenDisabled() {
    var fast = new ChassisVelocities(3, 0, 0);
    assertTrue(Swerve.visionMayCorrectHeading(estimate(1, 2), true, fast, fast));
  }

  @Test
  void multiTagCorrectsHeadingWhenStill() {
    assertTrue(Swerve.visionMayCorrectHeading(estimate(1, 2), false, still, still));
  }

  @Test
  void fullVelocityStraightIsNotStill() {
    // a yaw-rate-only gate would let this through
    var straight = new ChassisVelocities(4, 0, 0);
    assertFalse(Swerve.visionMayCorrectHeading(estimate(1, 2), false, straight, straight));
  }

  @Test
  void spinningInPlaceIsNotStill() {
    var spin = new ChassisVelocities(0, 0, 1);
    assertFalse(Swerve.visionMayCorrectHeading(estimate(1, 2), false, spin, spin));
  }

  @Test
  void eitherRawOrFilteredMotionBlocks() {
    var moving = new ChassisVelocities(1, 0, 0);
    assertFalse(Swerve.visionMayCorrectHeading(estimate(1, 2), false, moving, still));
    assertFalse(Swerve.visionMayCorrectHeading(estimate(1, 2), false, still, moving));
  }
}
