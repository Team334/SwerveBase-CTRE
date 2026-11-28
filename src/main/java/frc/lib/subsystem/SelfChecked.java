package frc.lib.subsystem;

import static org.wpilib.command2.Commands.*;

import org.wpilib.command2.Command;
import org.wpilib.command2.SequentialCommandGroup;
import frc.lib.fault.FaultsTable.FaultType;

public interface SelfChecked {
  /**
   * Returns a Command that self checks this system. This command should utilize the advanced
   * subsystem's {@link AdvancedSubsystem#addFault(String, FaultType)}.
   */
  public default Command selfCheck() {
    return none();
  }

  /**
   * Places an empty instant command at the front of a sequential command group.
   *
   * <p>This is useful because the second self check command gets called in the same iteration as
   * the first one (due to the nature of sequential command groups in wpilib).
   *
   * @param commands The commands to include in this composition.
   */
  public default Command shiftSequence(Command... commands) {
    var shiftedSequence = new SequentialCommandGroup(none());

    shiftedSequence.addCommands(commands);

    return shiftedSequence;
  }
}
