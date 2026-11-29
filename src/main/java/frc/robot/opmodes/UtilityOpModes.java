package frc.robot.opmodes;

import frc.lib.fault.FaultLogger;
import frc.robot.Robot;
import frc.robot.utils.FieldFrame;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Utility;
import org.wpilib.system.DataLogManager;

/**
 * Pit and characterization routines, one OpMode each. Selecting one only builds it; its command
 * runs after Enable.
 */
public final class UtilityOpModes {
  private UtilityOpModes() {}

  @Utility(name = "Self Check")
  public static class SelfCheck extends CommandOpMode {
    public SelfCheck(Robot r) {
      super(
          Command.noRequirements(
                  co -> {
                    DataLogManager.log("Robot Self Check Started");
                    co.await(r.swerve().fullSelfCheck());
                    DataLogManager.log("Robot Self Check Finished");
                  })
              .named("Robot Self Check"));
    }
  }

  @Utility(name = "Clear Faults")
  public static class ClearFaults extends CommandOpMode {
    public ClearFaults(Robot r) {
      super(Command.noRequirements(co -> FaultLogger.clear()).named("Clear Faults"));
    }
  }

  @Utility(name = "Reset Pose")
  public static class ResetPose extends CommandOpMode {
    public ResetPose(Robot r) {
      // the blue corner facing red, as before the Center/Red frame
      super(
          Command.noRequirements(co -> r.swerve().resetPose(FieldFrame.toRobotFrame(Pose2d.ZERO)))
              .named("Reset Pose"));
    }
  }

  @Utility(name = "Wheel Radius Characterization")
  public static class WheelRadiusCharacterization extends CommandOpMode {
    public WheelRadiusCharacterization(Robot r) {
      super(r.swerve().wheelRadiusCharacterization());
    }
  }

  @Utility(name = "Calculate Chassis MOI")
  public static class CalculateMOI extends CommandOpMode {
    public CalculateMOI(Robot r) {
      super(r.swerve().calculateMOI());
    }
  }

  // DS opmode names are capped at 32 characters
  @Utility(name = "Calculate Motor Max Speed/Torque")
  public static class CalculateMotorMaxSpeedAndTorque extends CommandOpMode {
    public CalculateMotorMaxSpeedAndTorque(Robot r) {
      super(r.swerve().calculateMotorMaxSpeedAndTorque());
    }
  }

  @Utility(name = "SysId Translation")
  public static class SysIdTranslation extends CommandOpMode {
    public SysIdTranslation(Robot r) {
      super(r.swerve().translationSysId());
    }
  }

  @Utility(name = "SysId Steer")
  public static class SysIdSteer extends CommandOpMode {
    public SysIdSteer(Robot r) {
      super(r.swerve().steerSysId());
    }
  }

  @Utility(name = "SysId Rotation")
  public static class SysIdRotation extends CommandOpMode {
    public SysIdRotation(Robot r) {
      super(r.swerve().rotationSysId());
    }
  }
}
