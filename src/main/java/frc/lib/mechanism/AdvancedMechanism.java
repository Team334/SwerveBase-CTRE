package frc.lib.mechanism;

import dev.doglog.DogLog;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import frc.lib.fault.FaultsTable;
import frc.lib.fault.FaultsTable.Fault;
import frc.lib.fault.FaultsTable.FaultType;
import java.util.HashSet;
import java.util.Set;

@Logged(strategy = Strategy.OPT_IN)
public abstract class AdvancedMechanism
    implements SelfChecked, AutoCloseable {
  // faults and the table containing them
  private final Set<Fault> _faults = new HashSet<Fault>();
  private final FaultsTable _faultsTable;

  private boolean _hasError = false;

  public AdvancedMechanism() {
    this(NetworkTableInstance.getDefault());
  }

  public AdvancedMechanism(NetworkTableInstance ntInst) {
    // ntInst is unused (faults are WPILib Alerts now); kept for API compatibility
    _faultsTable = new FaultsTable(getName() + " Faults");
  }

  /**
   * Returns the name of the command that's currently requiring this mechanism. Is "None" when the
   * command is null.
   */
  public final String currentCommandName() {
    var running = getRunningCommands();

    return running.isEmpty() ? "None" : running.get(0).name();
  }

  /** Adds a new fault under this mechanism. */
  public final void addFault(String description, FaultType faultType) {
    _hasError = (faultType == FaultType.ERROR);

    Fault fault = new Fault(description, faultType);

    DogLog.logFault(fault.toString(), null);

    _faults.add(fault);
    _faultsTable.set(_faults);
  }

  /** Clears this mechanism's faults. */
  public final void clearFaults() {
    _faults.clear();
    _faultsTable.set(_faults);

    _hasError = false;
  }

  /** Returns the faults belonging to this mechanism. */
  public final Set<Fault> getFaults() {
    return _faults;
  }

  /** Returns whether this mechanism contains the following fault. */
  public final boolean hasFault(String description, FaultType faultType) {
    return _faults.contains(new Fault(description, faultType));
  }

  /** Returns whether this mechanism has errors (has fault type of error). */
  public final boolean hasError() {
    return _hasError;
  }

  /** Returns a full Command that self checks this Mechanism for pre-match. */
  public final Command fullSelfCheck() {
    return run(co -> {
          clearFaults();
          // fork instead of until(): this outer command runs after its child each tick, so it
          // cancels the self check in the same tick an error is added, before the child resumes.
          var check = co.fork(selfCheck()).getForkedCommands().get(0).command();
          co.waitUntil(() -> hasError() || !Scheduler.getDefault().isRunning(check));
        })
        .named(getName() + " Self Check");
  }

  /** Call every robot loop; v3 has no automatic mechanism periodic. */
  public void periodic() {
    DogLog.log(getName() + "/Current Command", currentCommandName());
    DogLog.log(getName() + "/Has Error", _hasError);
  }

  @Override
  public void close() {
    _faultsTable.close();
  }
}
