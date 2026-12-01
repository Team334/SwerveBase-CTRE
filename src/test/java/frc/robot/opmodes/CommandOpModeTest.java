package frc.robot.opmodes;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;

public class CommandOpModeTest {
  @BeforeEach
  public void setup() {
    setupTests();
  }

  @AfterEach
  public void close() {
    reset();
  }

  @Test
  public void endCancelsCommand() {
    var cmd = Command.noRequirements(co -> co.park()).named("Park");
    var op = new CommandOpMode(cmd) {};

    op.start();
    fastForward(1);
    assertTrue(Scheduler.getDefault().isRunning(cmd));

    op.end();
    fastForward(1);
    assertFalse(Scheduler.getDefault().isRunning(cmd));
  }
}
