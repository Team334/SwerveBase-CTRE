package frc.robot;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import java.lang.reflect.Field;
import java.util.Arrays;
import java.util.Map;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Watchdog;
import org.wpilib.telemetry.TelemetryRegistry;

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
  public void fmsFileOnlySwitchesOnce() {
    // RobotBase's NT backend until the fms connects
    assertInstanceOf(NetworkTablesTelemetryBackend.class, TelemetryRegistry.getBackend(""));

    DriverStationSim.setFmsAttached(true);
    DriverStationSim.notifyNewData();

    assertTrue(RobotState.isFMSAttached());

    _robot.robotPeriodic();

    // once the fms connects, it should be file only
    var after = TelemetryRegistry.getBackend("");
    assertInstanceOf(DataLogTelemetryBackend.class, after);

    _robot.robotPeriodic();

    assertSame(after, TelemetryRegistry.getBackend(""));
  }

  @Test
  public void watchdogTimeoutRaised() throws ReflectiveOperationException {
    Field watchdogField = OpModeRobot.class.getDeclaredField("m_watchdog");
    watchdogField.setAccessible(true);

    assertEquals(10, ((Watchdog) watchdogField.get(_robot)).getTimeout(), 1e-9);
  }

  @Test
  public void opModesRegistered() {
    Map<String, RobotMode> opModes =
        Arrays.stream(DriverStationSim.getOpModeOptions())
            .collect(Collectors.toMap(o -> o.name, OpModeOption::getMode));

    assertEquals(
        Map.ofEntries(
            Map.entry("Drive", RobotMode.TELEOPERATED),
            Map.entry("Example", RobotMode.AUTONOMOUS),
            Map.entry("Self Check", RobotMode.UTILITY),
            Map.entry("Clear Faults", RobotMode.UTILITY),
            Map.entry("Reset Pose", RobotMode.UTILITY),
            Map.entry("Wheel Radius Characterization", RobotMode.UTILITY),
            Map.entry("Calculate Chassis MOI", RobotMode.UTILITY),
            Map.entry("Calculate Motor Max Speed/Torque", RobotMode.UTILITY),
            Map.entry("SysId Translation", RobotMode.UTILITY),
            Map.entry("SysId Steer", RobotMode.UTILITY),
            Map.entry("SysId Rotation", RobotMode.UTILITY)),
        opModes);
  }
}
