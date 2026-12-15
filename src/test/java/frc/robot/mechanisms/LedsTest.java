package frc.robot.mechanisms;

import static frc.lib.util.UnitTestingUtil.reset;
import static frc.lib.util.UnitTestingUtil.setupTests;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import frc.robot.Constants.Ports;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.led.LEDPattern;
import org.wpilib.simulation.AddressableLEDSim;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.util.Color;

public class LedsTest {
  private Scheduler _scheduler;
  private Leds _leds;

  @BeforeEach
  public void setup() {
    setupTests();
    _scheduler = Scheduler.createIndependentScheduler();
    _leds = new Leds(_scheduler);
  }

  @AfterEach
  public void close() {
    reset(_leds);
  }

  private static int[] led(int index) {
    byte[] data = new AddressableLEDSim(Ports.ledChannel).getData();
    int offset = index * 3;
    return new int[] {data[offset] & 0xFF, data[offset + 1] & 0xFF, data[offset + 2] & 0xFF};
  }

  @Test
  public void showsSolidColor() {
    _scheduler.schedule(_leds.show(LEDPattern.solid(Color.RED)));
    _scheduler.run();

    assertArrayEquals(new int[] {255, 0, 0}, led(0));
  }

  @Test
  public void showsWhileDisabled() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
    assertFalse(RobotState.isEnabled());

    _scheduler.schedule(_leds.show(LEDPattern.solid(Color.GREEN)));
    _scheduler.run();

    // WPILib Color.GREEN is #008000.
    assertArrayEquals(new int[] {0, 128, 0}, led(0));
  }
}
