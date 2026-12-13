package frc.robot.utils;

import choreo.trajectory.SwerveSample;
import frc.robot.Constants.FieldConstants;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Converts blue-wall-frame data (Choreo, field files) into the robot's Center/Red frame.
 *
 * <p>TODO: ChoreoLib 2027.0.0-alpha-3 is a transitional build that still uses the 2026 (blue
 * corner) schema. When Choreo moves trajectories to the center origin, stop converting Choreo
 * samples here or they will be converted twice. https://github.com/SleipnirGroup/Choreo/pull/1514
 */
public final class FieldFrame {
  /** Where the Center/Red origin sits in the blue-wall frame. */
  public static final Pose2d ORIGIN_BLUE_FRAME = FieldConstants.field.getOrigin().toPose2d();

  private FieldFrame() {}

  public static Pose2d toRobotFrame(Pose2d bluePose) {
    return bluePose.relativeTo(ORIGIN_BLUE_FRAME);
  }

  public static Rotation2d toRobotFrame(Rotation2d blueRotation) {
    return blueRotation.minus(ORIGIN_BLUE_FRAME.getRotation());
  }

  /** Inverse of {@link #toRobotFrame(Rotation2d)}, for devices that want blue-frame yaw. */
  public static Rotation2d toBlueFrame(Rotation2d robotRotation) {
    return robotRotation.plus(ORIGIN_BLUE_FRAME.getRotation());
  }

  /** Rotates a blue-frame vector (velocity/acceleration) into the robot frame. */
  public static Translation2d rotateVector(double vx, double vy) {
    return new Translation2d(vx, vy).rotateBy(ORIGIN_BLUE_FRAME.getRotation().unaryMinus());
  }

  /** Converts pose, velocity, acceleration and module forces; t, omega and alpha are unchanged. */
  public static SwerveSample toRobotFrame(SwerveSample s) {
    var pose = toRobotFrame(s.getPose());
    var v = rotateVector(s.vx, s.vy);
    var a = rotateVector(s.ax, s.ay);
    // module forces are field-relative too (Choreo's alliance flip negates them)
    double[] fx = new double[s.moduleForcesX().length];
    double[] fy = new double[s.moduleForcesY().length];
    for (int i = 0; i < fx.length; i++) {
      var f = rotateVector(s.moduleForcesX()[i], s.moduleForcesY()[i]);
      fx[i] = f.getX();
      fy[i] = f.getY();
    }
    return new SwerveSample(
        s.t,
        pose.getX(),
        pose.getY(),
        pose.getRotation().getRadians(),
        v.getX(),
        v.getY(),
        s.omega,
        a.getX(),
        a.getY(),
        s.alpha,
        fx,
        fy);
  }

  public static Rotation2d operatorForward(Alliance alliance) {
    return toRobotFrame(alliance == Alliance.RED ? Rotation2d.k180deg : Rotation2d.ZERO);
  }
}
