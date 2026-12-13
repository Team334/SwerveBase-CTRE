package frc.robot.opmodes;

import frc.robot.Robot;
import org.wpilib.opmode.Autonomous;

/** Autonomous routines, one OpMode each. */
public final class AutoOpModes {
  private AutoOpModes() {}

  @Autonomous(name = "Example")
  public static class Example extends CommandOpMode {
    public Example(Robot r) {
      super(r.autos().example());
    }
  }

  @Autonomous(name = "trenchNeutralBump")
  public static class TrenchNeutralBump extends CommandOpMode {
    public TrenchNeutralBump(Robot r) {
      super(r.autos().trenchNeutralBump());
    }
  }
}
