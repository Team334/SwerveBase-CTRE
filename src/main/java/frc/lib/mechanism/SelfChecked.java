package frc.lib.mechanism;

import frc.lib.fault.FaultsTable.FaultType;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/**
 * A Commands v3 {@link Mechanism} that can check its own hardware before a match. Implement this
 * (or extend {@link AdvancedMechanism}) instead of implementing {@link Mechanism} directly.
 */
public interface SelfChecked extends Mechanism {
  /**
   * Returns a Command that self checks this system. This command should utilize the advanced
   * mechanism's {@link AdvancedMechanism#addFault(String, FaultType)}. By default it finishes
   * immediately.
   */
  public default Command selfCheck() {
    return run(co -> {}).named(getName() + " Checks");
  }
}
