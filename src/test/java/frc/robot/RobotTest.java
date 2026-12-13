package frc.robot;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Collectors;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.driverstation.RobotState;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.hardware.hal.OpModeOption;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.telemetry.TelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

public class RobotTest {
  private Robot _robot;
  private TelemetryBackend _rootBackend;

  @BeforeEach
  public void setup() {
    setupTests();

    _robot = new Robot(getNtInst());

    // each Robot registers a fresh root backend
    _rootBackend = TelemetryRegistry.getBackend("");
  }

  @AfterEach
  public void close() {
    DriverStationSim.setFmsAttached(false);
    DriverStationSim.notifyNewData();

    // so later tests don't log to the fms DataLog backend; "/Robot" can't be unregistered, but it
    // routes to this same backend
    TelemetryRegistry.registerBackend("", _rootBackend);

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

    // once the fms connects, DogLog's root keys should be file only
    var after = TelemetryRegistry.getBackend("");
    assertInstanceOf(DataLogTelemetryBackend.class, after);

    var dogLog = TelemetryRegistry.getBackend("Auto/Current Trajectory");
    assertInstanceOf(DataLogTelemetryBackend.class, dogLog);

    // while Epilogue, under its root, keeps the original NT backend
    String epilogueKey = Epilogue.getConfig().root + "/Swerve/Pose";
    var epilogue = TelemetryRegistry.getBackend(epilogueKey);
    assertInstanceOf(NetworkTablesTelemetryBackend.class, epilogue);
    assertSame(_rootBackend, epilogue);

    _robot.robotPeriodic();

    assertSame(after, TelemetryRegistry.getBackend(""));
    assertSame(dogLog, TelemetryRegistry.getBackend("Auto/Current Trajectory"));
    assertSame(epilogue, TelemetryRegistry.getBackend(epilogueKey));
  }

  @Test
  public void opModesRegistered() {
    Map<String, RobotMode> opModes =
        Arrays.stream(DriverStationSim.getOpModeOptions())
            .collect(Collectors.toMap(o -> o.name, OpModeOption::getMode));

    assertEquals(
        Map.ofEntries(
            Map.entry("Comp Drive", RobotMode.TELEOPERATED),
            Map.entry("Testing Drive", RobotMode.TELEOPERATED),
            Map.entry("Example", RobotMode.AUTONOMOUS),
            Map.entry("Self Check", RobotMode.UTILITY),
            Map.entry("Clear Faults", RobotMode.UTILITY),
            Map.entry("Reset Pose", RobotMode.UTILITY),
            Map.entry("Wheel Radius Characterization", RobotMode.UTILITY),
            Map.entry("Calculate Chassis MOI", RobotMode.UTILITY),
            Map.entry("Calculate Motor Max Speed/Torque", RobotMode.UTILITY),
            Map.entry("Translation Forward Quasistatic", RobotMode.UTILITY),
            Map.entry("Translation Reverse Quasistatic", RobotMode.UTILITY),
            Map.entry("Translation Forward Dynamic", RobotMode.UTILITY),
            Map.entry("Translation Reverse Dynamic", RobotMode.UTILITY),
            Map.entry("Steer Forward Quasistatic", RobotMode.UTILITY),
            Map.entry("Steer Reverse Quasistatic", RobotMode.UTILITY),
            Map.entry("Steer Forward Dynamic", RobotMode.UTILITY),
            Map.entry("Steer Reverse Dynamic", RobotMode.UTILITY),
            Map.entry("Rotation Forward Quasistatic", RobotMode.UTILITY),
            Map.entry("Rotation Reverse Quasistatic", RobotMode.UTILITY),
            Map.entry("Rotation Forward Dynamic", RobotMode.UTILITY),
            Map.entry("Rotation Reverse Dynamic", RobotMode.UTILITY)),
        opModes);
  }
}
