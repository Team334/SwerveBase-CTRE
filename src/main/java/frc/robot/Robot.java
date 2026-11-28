// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.command2.Commands.runOnce;
import static org.wpilib.command2.Commands.sequence;
import static org.wpilib.command2.button.RobotModeTriggers.autonomous;

import choreo.auto.AutoChooser;
import com.ctre.phoenix6.SignalLogger;
import dev.doglog.DogLog;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.Logged.Strategy;
import org.wpilib.epilogue.logging.EpilogueBackend;
import org.wpilib.epilogue.logging.FileBackend;
import org.wpilib.epilogue.logging.NTEpilogueBackend;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.util.runtime.ClassPreloader;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.framework.IterativeRobotBase;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.framework.TimedRobot;
import org.wpilib.system.Watchdog;
import org.wpilib.smartdashboard.SmartDashboard;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.StartEndCommand;
import org.wpilib.command2.button.CommandXboxController;
import frc.lib.GcStatsCollector;
import frc.lib.InputStream;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable.FaultType;
import frc.robot.Constants.Ports;
import frc.robot.commands.Autos;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Swerve;
import java.lang.reflect.Field;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
@Logged(strategy = Strategy.OPT_IN)
public class Robot extends TimedRobot {
  // controllers
  private final CommandXboxController _driverController =
      new CommandXboxController(Ports.driverController);

  // subsystems
  @Logged(name = "Swerve")
  private final Swerve _swerve = TunerConstants.createDrivetrain();

  private final Autos _autos = new Autos(_swerve);

  private final NetworkTableInstance _ntInst;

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
    _ntInst = ntInst;

    // set up loggers
    DogLog.setOptions(DogLog.getOptions().withCaptureDs(true).withNtTunables(true));
    DogLog.setPdh(new PowerDistribution());

    setFileOnly(false); // file-only once connected to fms

    Epilogue.bind(this);
    SignalLogger.start();

    DriverStation.silenceJoystickConnectionWarning(isSimulation());

    FaultLogger.setup(_ntInst);

    configureDriverBindings();

    SmartDashboard.putData(
        "Reset Pose", runOnce(() -> _swerve.resetPose(Pose2d.kZero)).ignoringDisable(true));
    SmartDashboard.putData("Reset Heading", _swerve.resetHeading());

    SmartDashboard.putData("Toggle Field Oriented", _swerve.toggleFieldOriented());

    SmartDashboard.putData("Wheel Radius Characterization", _swerve.wheelRadiusCharacterization());

    SmartDashboard.putData("Calculate Chassis MOI", _swerve.calculateMOI());
    SmartDashboard.putData(
        "Calculate Motor Max Speed And Torque", _swerve.calculateMotorMaxSpeedAndTorque());

    SmartDashboard.putData(
        "Robot Self Check",
        sequence(
                runOnce(() -> DataLogManager.log("Robot Self Check Started")),
                _swerve.fullSelfCheck(),
                runOnce(() -> DataLogManager.log("Robot Self Check Finished")))
            .withName("Robot Self Check"));

    SmartDashboard.putData(
        runOnce(FaultLogger::clear).ignoringDisable(true).withName("Clear Faults"));
    addPeriodic(FaultLogger::update, 1);

    AutoChooser chooser = new AutoChooser();
    chooser.addRoutine("Example", _autos::example);
    SmartDashboard.putData("Auto Chooser", chooser);

    autonomous().whileTrue(chooser.selectedCommandScheduler());

    preventChoreoDelay();
  }

  /** Watchdog config / class preloading needed to prevent choreo delay. */
  private void preventChoreoDelay() {
    // something slow about watchdog's printEpochs() when there's a loop overrun (Tracer
    // printEpochs() DS writes?)
    // more here: https://www.chiefdelphi.com/t/choreo-autonomous-loop-overruns/495597/21
    final double loopOverrunWarningPeriod = 10;

    try {
      Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
      watchdogField.setAccessible(true);
      Watchdog watchdog = (Watchdog) watchdogField.get(this);
      watchdog.setTimeout(loopOverrunWarningPeriod);
    } catch (Exception e) {
      FaultLogger.report("Failed to increase watchdog timeout", FaultType.ERROR);
    }

    CommandScheduler.getInstance().setPeriod(loopOverrunWarningPeriod);

    // preloading long-loading classes used on auton init by choreo
    ClassPreloader.preload(
        "org.wpilib.math.geometry.Transform2d",
        "org.wpilib.math.geometry.Twist2d",
        "java.lang.FdLibm$Hypot",
        "choreo.trajectory.Trajectory",
        "choreo.trajectory.SwerveSample");
  }

  // set logging to be file only or not
  private void setFileOnly(boolean fileOnly) {
    DogLog.setOptions(DogLog.getOptions().withNtPublish(!fileOnly));

    if (fileOnly) {
      Epilogue.getConfig().backend = new FileBackend(DataLogManager.getLog());
      return;
    }

    // if doing both file and nt logging, use the datalogger multilogger setup
    Epilogue.getConfig().backend =
        EpilogueBackend.multi(
            new NTEpilogueBackend(_ntInst), new FileBackend(DataLogManager.getLog()));
  }

  private void configureDriverBindings() {
    final InputStream baseVelX =
        InputStream.of(_driverController::getLeftY).deadband(0.02, 1).negate().signedPow(2);

    final InputStream baseVelY =
        InputStream.of(_driverController::getLeftX).deadband(0.02, 1).negate().signedPow(2);

    final InputStream baseVelOmega =
        InputStream.of(_driverController::getRightX).deadband(0.02, 1).negate().signedPow(2);

    _swerve.setDefaultCommand(
        _swerve
            .drive(
                baseVelX.scale(_swerve::getDriverTranslationalVelocity),
                baseVelY.scale(_swerve::getDriverTranslationalVelocity),
                baseVelOmega.scale(_swerve::getDriverAngularVelocity))
            .beforeStarting(() -> _swerve.isOpenLoop = true)
            .withName("Drive"));

    _driverController.x().whileTrue(_swerve.brake());
    _driverController.a().onTrue(_swerve.toggleFieldOriented());
    _driverController.y().onTrue(_swerve.resetHeading());

    _driverController
        .povUp()
        .toggleOnTrue(
            new StartEndCommand(
                () -> _swerve.setDefenseMode(true), () -> _swerve.setDefenseMode(false)));
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    DogLog.time("Timing/Robot/robotPeriodic()");

    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();

    if (RobotState.isFMSAttached() && !_fileOnlySet) {
      setFileOnly(true);

      _fileOnlySet = true;
    }

    _gcStatsCollector.update();

    DogLog.timeEnd("Timing/Robot/robotPeriodic()");

    DogLog.timeEnd("Timing/Robot/Full Loop");
    DogLog.time("Timing/Robot/Full Loop");
  }

  @Override
  public void utilityInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void close() {
    super.close();

    _swerve.close();
  }
}
