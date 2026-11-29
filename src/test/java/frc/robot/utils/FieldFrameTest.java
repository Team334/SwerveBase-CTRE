package frc.robot.utils;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.Constants.FieldConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class FieldFrameTest {
  private static final double L = FieldConstants.field.getFieldLength();
  private static final double W = FieldConstants.field.getFieldWidth();

  @Test
  void centerMapsToOrigin() {
    var p = FieldFrame.toRobotFrame(new Pose2d(L / 2, W / 2, Rotation2d.ZERO));
    assertEquals(0, p.getX(), 1e-9);
    assertEquals(0, p.getY(), 1e-9);
    assertEquals(180, Math.abs(p.getRotation().getDegrees()), 1e-9);
  }

  @Test
  void blueCornerMapsToPositiveCorner() {
    var p = FieldFrame.toRobotFrame(Pose2d.ZERO);
    assertEquals(L / 2, p.getX(), 1e-9);
    assertEquals(W / 2, p.getY(), 1e-9);
  }

  @Test
  void velocityRotates() {
    var v = FieldFrame.rotateVector(1, 0);
    assertEquals(-1, v.getX(), 1e-9);
    assertEquals(0, v.getY(), 1e-9);
  }

  @Test
  void operatorForwardOpposesByAlliance() {
    assertEquals(
        180,
        Math.abs(
            FieldFrame.operatorForward(Alliance.BLUE)
                .minus(FieldFrame.operatorForward(Alliance.RED))
                .getDegrees()),
        1e-9);
  }

  @Test
  void operatorForwardIsZeroForRed() {
    // +X faces away from the red wall
    assertEquals(0, FieldFrame.operatorForward(Alliance.RED).getDegrees(), 1e-9);
    assertEquals(180, Math.abs(FieldFrame.operatorForward(Alliance.BLUE).getDegrees()), 1e-9);
  }
}
