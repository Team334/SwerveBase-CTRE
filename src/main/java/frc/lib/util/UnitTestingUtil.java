package frc.lib.util;

import static org.wpilib.units.Units.Seconds;

import dev.doglog.DogLog;
import frc.lib.fault.FaultLogger;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.units.measure.Time;

/** Provides helper methods that run a command when performing unit tests. */
public class UnitTestingUtil {
  public static final Time TICK_RATE = Seconds.of(0.02);

  private static NetworkTableInstance _ntInst = null;

  /**
   * Returns the network tables instance for the current unit test. This is null when there is no
   * unit test running.
   */
  public static NetworkTableInstance getNtInst() {
    return _ntInst;
  }

  /** Sets up DS and initializes HAL with default values and asserts that it doesn't fail. */
  public static void setupTests() {
    assert HAL.initialize();

    _ntInst = NetworkTableInstance.create();

    DriverStationSim.setEnabled(true);
    DriverStationBackend.silenceJoystickConnectionAlert(true);
    DriverStationSim.notifyNewData();

    assert RobotState.isEnabled();

    DogLog.setEnabled(false); // disabling doglog since it logs to the default nt instance

    // what RobotBase does on a robot, but on the test instance; without a backend, direct
    // Telemetry.log calls print "no backend for path" warnings
    TelemetryRegistry.registerBackend("", new NetworkTablesTelemetryBackend(_ntInst, "/Telemetry"));

    FaultLogger.setup(_ntInst);
    FaultLogger.enableConsole(false);

    // delay 100 ms to wait for CTRE device enable
    Timer.delay(0.100);
  }

  /**
   * Resets CommandScheduler and NT and closes all closeables. Please call in an @AfterEach method!
   *
   * @param closeables All closeables that need to be closed.
   */
  public static void reset(AutoCloseable... closeables) {
    _ntInst.close();
    _ntInst = null;

    Scheduler.getDefault().cancelAll();

    for (AutoCloseable closeable : closeables) {
      try {
        closeable.close();
      } catch (Exception e) {
        e.printStackTrace();
      }
    }

    FaultLogger.clear();
    FaultLogger.unregisterAll();

    HAL.shutdown();
  }

  /**
   * Runs CommandScheduler and updates timer repeatedly to fast forward mechanisms and run commands.
   *
   * @param ticks The number of times CommandScheduler is run.
   */
  public static void fastForward(int ticks) {
    for (int i = 0; i < ticks; i++) {
      Scheduler.getDefault().run();
      SimHooks.stepTiming(TICK_RATE.in(Seconds));
    }
  }

  /**
   * Fasts forward in time by running CommandScheduler and updating timer.
   *
   * @param time The time to run for.
   */
  public static void fastForward(Time time) {
    fastForward((int) (time.in(Seconds) / TICK_RATE.in(Seconds)));
  }

  /**
   * Runs CommandScheduler and updates timer to fast forward mechanisms by 4 seconds and run
   * commands.
   */
  public static void fastForward() {
    fastForward(Seconds.of(4));
  }

  /**
   * Schedules and runs a command.
   *
   * @param command The command to run.
   */
  public static void run(Command command) {
    Scheduler.getDefault().schedule(command);
    Scheduler.getDefault().run();
  }

  /**
   * Schedules and runs a command.
   *
   * @param command The command to run.
   * @param runs The number of times CommandScheduler is run.
   */
  public static void run(Command command, int runs) {
    Scheduler.getDefault().schedule(command);
    fastForward(runs);
  }

  /**
   * Schedule and runs a command.
   *
   * @param command The command to run.
   * @param time The time to run it for.
   */
  public static void run(Command command, Time time) {
    Scheduler.getDefault().schedule(command);
    fastForward(time);
  }

  /**
   * Schedules a command and runs it until it ends. Be careful -- if the command you give never
   * ends, this will be an infinite loop!
   *
   * @param command The command to run.
   */
  public static void runToCompletion(Command command) {
    Scheduler.getDefault().schedule(command);

    fastForward(1);

    while (Scheduler.getDefault().isRunning(command)) {
      fastForward(1);
    }
  }
}
