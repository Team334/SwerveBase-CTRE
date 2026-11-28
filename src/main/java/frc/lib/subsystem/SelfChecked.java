package frc.lib.subsystem;

import frc.lib.fault.FaultsTable.FaultType;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public interface SelfChecked extends Mechanism {
  /**
   * Returns a Command that self checks this system. This command should utilize the advanced
   * subsystem's {@link AdvancedSubsystem#addFault(String, FaultType)}. By default it finishes
   * immediately.
   */
  public default Command selfCheck() {
    return run(co -> {}).named(getName() + " Self Check");
  }
}
