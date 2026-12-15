package frc.robot.mechanisms;

import frc.lib.mechanism.AdvancedMechanism;
import frc.robot.Constants.Ports;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.led.AddressableLED;
import org.wpilib.hardware.led.AddressableLEDBuffer;
import org.wpilib.hardware.led.LEDPattern;

public class Leds extends AdvancedMechanism {
  private final AddressableLED _led = new AddressableLED(Ports.ledChannel);
  private final AddressableLEDBuffer _buffer = new AddressableLEDBuffer(Ports.ledCount);

  public Leds() {
    this(Scheduler.getDefault());
  }

  public Leds(Scheduler scheduler) {
    super(scheduler);
    _led.setLength(Ports.ledCount);
    setDefaultCommand(show(LEDPattern.OFF));
  }

  /** Redraws the pattern every scheduler loop so animated patterns keep moving. */
  public Command show(LEDPattern pattern) {
    return runRepeatedly(
            () -> {
              pattern.applyTo(_buffer);
              _led.setData(_buffer);
            })
        .named("Show LEDs");
  }

  @Override
  public boolean controllableDuringDisabled() {
    return true;
  }

  @Override
  public void close() {
    super.close();
    _led.close();
  }
}
