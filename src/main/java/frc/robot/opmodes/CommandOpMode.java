package frc.robot.opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.PeriodicOpMode;

/** An OpMode that runs one command while it's enabled. */
public abstract class CommandOpMode extends PeriodicOpMode {
  private final Command _command;

  protected CommandOpMode(Command command) {
    _command = command;
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(_command);
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(_command);
  }
}
