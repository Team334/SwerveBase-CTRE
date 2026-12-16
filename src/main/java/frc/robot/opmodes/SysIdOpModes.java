package frc.robot.opmodes;

import frc.lib.SysId.Test;
import frc.robot.Robot;
import org.wpilib.opmode.Utility;

/**
 * SysId tests, one OpMode per test (like R2026's four dashboard buttons per routine). Run all four
 * of a routine in the same robot session so they land in one log. Comment out the routines you
 * aren't using so the DS list stays short. Group them by mechanism ("Swerve SysId", "Arm SysId"; DS
 * groups are capped at 12 characters) so each mechanism's tests sit together on the DS.
 */
public final class SysIdOpModes {
  private SysIdOpModes() {}

  // Swerve Translation: voltage drive gains. Off because the drive closes its loop in
  // TorqueCurrentFOC, which SysId doesn't fit; tune kS then kP instead (docs/tuning/swerve.md).
  // Uncomment only if the drive goes back to ClosedLoopOutputType.Voltage.

  // @Utility(name = "Translation Forward Quasistatic", group = "Swerve SysId")
  // public static class TranslationForwardQuasistatic extends CommandOpMode {
  //   public TranslationForwardQuasistatic(Robot r) {
  //     super(r.swerve().translationSysId(Test.FORWARD_QUASISTATIC));
  //   }
  // }

  // @Utility(name = "Translation Reverse Quasistatic", group = "Swerve SysId")
  // public static class TranslationReverseQuasistatic extends CommandOpMode {
  //   public TranslationReverseQuasistatic(Robot r) {
  //     super(r.swerve().translationSysId(Test.REVERSE_QUASISTATIC));
  //   }
  // }

  // @Utility(name = "Translation Forward Dynamic", group = "Swerve SysId")
  // public static class TranslationForwardDynamic extends CommandOpMode {
  //   public TranslationForwardDynamic(Robot r) {
  //     super(r.swerve().translationSysId(Test.FORWARD_DYNAMIC));
  //   }
  // }

  // @Utility(name = "Translation Reverse Dynamic", group = "Swerve SysId")
  // public static class TranslationReverseDynamic extends CommandOpMode {
  //   public TranslationReverseDynamic(Robot r) {
  //     super(r.swerve().translationSysId(Test.REVERSE_DYNAMIC));
  //   }
  // }

  // Swerve Steer: steer gains

  @Utility(
      name = "Steer Forward Quasistatic",
      group = "Swerve SysId") // cant be more than 12 char for group name
  public static class SteerForwardQuasistatic extends CommandOpMode {
    public SteerForwardQuasistatic(Robot r) {
      super(r.swerve().steerSysId(Test.FORWARD_QUASISTATIC));
    }
  }

  @Utility(name = "Steer Reverse Quasistatic", group = "Swerve SysId")
  public static class SteerReverseQuasistatic extends CommandOpMode {
    public SteerReverseQuasistatic(Robot r) {
      super(r.swerve().steerSysId(Test.REVERSE_QUASISTATIC));
    }
  }

  @Utility(name = "Steer Forward Dynamic", group = "Swerve SysId")
  public static class SteerForwardDynamic extends CommandOpMode {
    public SteerForwardDynamic(Robot r) {
      super(r.swerve().steerSysId(Test.FORWARD_DYNAMIC));
    }
  }

  @Utility(name = "Steer Reverse Dynamic", group = "Swerve SysId")
  public static class SteerReverseDynamic extends CommandOpMode {
    public SteerReverseDynamic(Robot r) {
      super(r.swerve().steerSysId(Test.REVERSE_DYNAMIC));
    }
  }

  // Swerve Rotation: heading gains, and per-module kA for the chassis MOI

  @Utility(name = "Rotation Forward Quasistatic", group = "Swerve SysId")
  public static class RotationForwardQuasistatic extends CommandOpMode {
    public RotationForwardQuasistatic(Robot r) {
      super(r.swerve().rotationSysId(Test.FORWARD_QUASISTATIC));
    }
  }

  @Utility(name = "Rotation Reverse Quasistatic", group = "Swerve SysId")
  public static class RotationReverseQuasistatic extends CommandOpMode {
    public RotationReverseQuasistatic(Robot r) {
      super(r.swerve().rotationSysId(Test.REVERSE_QUASISTATIC));
    }
  }

  @Utility(name = "Rotation Forward Dynamic", group = "Swerve SysId")
  public static class RotationForwardDynamic extends CommandOpMode {
    public RotationForwardDynamic(Robot r) {
      super(r.swerve().rotationSysId(Test.FORWARD_DYNAMIC));
    }
  }

  @Utility(name = "Rotation Reverse Dynamic", group = "Swerve SysId")
  public static class RotationReverseDynamic extends CommandOpMode {
    public RotationReverseDynamic(Robot r) {
      super(r.swerve().rotationSysId(Test.REVERSE_DYNAMIC));
    }
  }
}
