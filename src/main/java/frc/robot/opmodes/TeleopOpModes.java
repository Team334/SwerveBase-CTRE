package frc.robot.opmodes;

import frc.robot.Constants.SwerveConstants;
import frc.robot.Robot;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * Driver control. Both drive with the swerve default command; they only differ in full-stick
 * velocity, which are set in start() because constructors run on DS selection, not on Enable.
 */
public final class TeleopOpModes {
  private TeleopOpModes() {}

  @Teleop(name = "Comp Drive")
  public static class CompDrive extends PeriodicOpMode {
    private final Robot _robot;

    public CompDrive(Robot r) {
      _robot = r;
    }

    @Override
    public void start() {
      _robot
          .swerve()
          .setDriverVelocities(
              SwerveConstants.compTranslationalVelocity, SwerveConstants.compAngularVelocity);
    }
  }

  @Teleop(name = "Testing Drive")
  public static class TestingDrive extends PeriodicOpMode {
    private final Robot _robot;

    public TestingDrive(Robot r) {
      _robot = r;
    }

    @Override
    public void start() {
      _robot
          .swerve()
          .setDriverVelocities(
              SwerveConstants.testingTranslationalVelocity, SwerveConstants.testingAngularVelocity);
    }
  }
}
