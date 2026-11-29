// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.SignalLogger;
import dev.doglog.DogLog;
import frc.lib.GcStatsCollector;
import frc.lib.InputStream;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable.FaultType;
import frc.robot.Constants.Ports;
import frc.robot.commands.Autos;
import frc.robot.generated.TunerConstants;
import frc.robot.mechanisms.Swerve;
import java.lang.reflect.Field;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Watchdog;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.util.runtime.ClassPreloader;

/**
 * The main robot class. OpModes in {@code frc.robot.opmodes} are registered automatically by
 * {@link OpModeRobot}. If you change the name of this class or the package after creating this
 * project, you must also update the Main.java file in the project.
 */
@Logged(strategy = Strategy.OPT_IN)
public class Robot extends OpModeRobot {
  // controllers
  private final CommandXboxController _driverController =
      new CommandXboxController(Ports.driverController);

  // mechanisms
  @Logged(name = "Swerve")
  private final Swerve _swerve = TunerConstants.createDrivetrain();

  private final Autos _autos = new Autos(_swerve);

  // TODO: confirm the PDH's CAN bus port on SystemCore
  private final PowerDistribution _pdh = new PowerDistribution(CANPort.CAN_S0); // REV = 1, CTRE = 0

  private final GcStatsCollector _gcStatsCollector = new GcStatsCollector();

  private boolean _fileOnlySet = false;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    this(NetworkTableInstance.getDefault());
  }

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot(NetworkTableInstance ntInst) {
    super(Constants.robotPeriod.in(Seconds));

    // set up loggers
    DogLog.setOptions(DogLog.getOptions().withCaptureDs(true).withNtTunables(true));
    DogLog.setPdh(_pdh);

    // Epilogue.bind only accepts a TimedRobot
    addPeriodic(() -> Epilogue.update(this), getPeriod());
    SignalLogger.start();

    DriverStationBackend.silenceJoystickConnectionAlert(isSimulation());

    FaultLogger.setup(ntInst);
    addPeriodic(FaultLogger::update, 1);

    configureDriverBindings();

    preventChoreoDelay();
  }

  /** Watchdog config / class preloading needed to prevent choreo delay. */
  private void preventChoreoDelay() {
    // something slow about watchdog's printEpochs() when there's a loop overrun (Tracer
    // printEpochs() DS writes?)
    // more here: https://www.chiefdelphi.com/t/choreo-autonomous-loop-overruns/495597/21
    final double loopOverrunWarningPeriod = 10;

    try {
      Field watchdogField = OpModeRobot.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningPeriod);
    } catch (Exception e) {
      FaultLogger.report("Failed to increase watchdog timeout", FaultType.ERROR);
    }

    // preloading long-loading classes used on auton init by choreo
    ClassPreloader.preload(
        "org.wpilib.math.geometry.Transform2d",
        "org.wpilib.math.geometry.Twist2d",
        "java.lang.FdLibm$Hypot",
        "choreo.trajectory.Trajectory",
        "choreo.trajectory.SwerveSample");
  }

  /** The drivetrain, for OpModes. */
  public Swerve swerve() {
    return _swerve;
  }

  /** The autonomous routines, for OpModes. */
  public Autos autos() {
    return _autos;
  }

  private void configureDriverBindings() {
    final InputStream baseVelX =
        InputStream.of(_driverController::getLeftY).deadband(0.02, 1).negate().signedPow(2);

    final InputStream baseVelY =
        InputStream.of(_driverController::getLeftX).deadband(0.02, 1).negate().signedPow(2);

    final InputStream baseVelOmega =
        InputStream.of(_driverController::getRightX).deadband(0.02, 1).negate().signedPow(2);

    _swerve.setDefaultCommand(
        _swerve.drive(
            baseVelX.scale(_swerve::getDriverTranslationalVelocity),
            baseVelY.scale(_swerve::getDriverTranslationalVelocity),
            baseVelOmega.scale(_swerve::getDriverAngularVelocity)));

    _driverController.x().whileTrue(_swerve.brake());
    _driverController.a().onTrue(_swerve.toggleFieldOriented());
    _driverController.y().onTrue(_swerve.resetHeading());

    _driverController.dpadUp().toggleOnTrue(_swerve.defenseModeToggle());
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and utility.
   */
  @Override
  public void robotPeriodic() {
    DogLog.time("Timing/Robot/robotPeriodic()");

    // v3 has no automatic mechanism periodic
    _swerve.periodic();

    // Runs the Scheduler. This is responsible for polling buttons, adding newly-scheduled
    // commands and running already-scheduled commands. This must be called from the robot's
    // periodic block in order for anything in the Command-based framework to work.
    Scheduler.getDefault().run();

    if (RobotState.isFMSAttached() && !_fileOnlySet) {
      // DogLog (root keys) goes file only at competition, Epilogue keeps NT. The root NT backend
      // moves under Epilogue's root first so it's still registered, not closed, when displaced.
      TelemetryRegistry.registerBackend(
          Epilogue.getConfig().root, TelemetryRegistry.getBackend(""));
      // DataLogManager already captures NT under "NT:", so these keys keep the names they had
      // before the fms connected
      TelemetryRegistry.registerBackend(
          "", new DataLogTelemetryBackend(DataLogManager.getLog(), "NT:/Telemetry"));

      _fileOnlySet = true;
    }

    _gcStatsCollector.update();

    DogLog.timeEnd("Timing/Robot/robotPeriodic()");

    DogLog.timeEnd("Timing/Robot/Full Loop");
    DogLog.time("Timing/Robot/Full Loop");
  }

  @Override
  public void simulationPeriodic() {
    _swerve.simulationPeriodic();
  }

  @Override
  public void close() {
    // the DS opmode list is static, so a second Robot in the same JVM could not re-register
    clearOpModes();

    super.close();

    _swerve.close();

    DogLog.setPdh(null);
    _pdh.close();
  }
}
