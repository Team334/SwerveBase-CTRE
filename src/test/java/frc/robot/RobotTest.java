package frc.robot;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import dev.doglog.DogLog;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.logging.FileBackend;
import org.wpilib.epilogue.logging.MultiBackend;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.simulation.DriverStationSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Disabled;
import org.junit.jupiter.api.Test;

@Disabled
public class RobotTest {
  private Robot _robot;

  @BeforeEach
  public void setup() {
    setupTests();

    _robot = new Robot(getNtInst());
  }

  @AfterEach
  public void close() {
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    reset(_robot);
  }

  @Test
  public void fmsFileOnly() {
    // at the start should be both nt and file logging
    assert Epilogue.getConfig().backend instanceof MultiBackend; // multilogger setup
    assert DogLog.getOptions().ntPublish().getAsBoolean();

    DriverStationSim.setFmsAttached(true);
    DriverStationSim.notifyNewData();

    assert RobotState.isFMSAttached();

    _robot.robotPeriodic();

    // once the fms connects, it should be file only
    assert Epilogue.getConfig().backend instanceof FileBackend;
    assertFalse(DogLog.getOptions().ntPublish());
  }
}
