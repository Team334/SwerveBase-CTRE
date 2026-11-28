// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.*;
import static org.wpilib.command2.Commands.sequence;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest.*;
import com.ctre.phoenix6.swerve.utility.WheelForceCalculator.Feedforwards;
import dev.doglog.DogLog;
import org.wpilib.epilogue.Logged;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.DoubleSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;
import frc.lib.InputStream;
import frc.lib.SysId;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable;
import frc.lib.fault.FaultsTable.Fault;
import frc.lib.fault.FaultsTable.FaultType;
import frc.lib.math.TimeoutLinearFilter;
import frc.lib.subsystem.SelfChecked;
import frc.lib.util.CTREUtil;
import frc.robot.Constants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Robot;
import frc.robot.generated.TunerConstants;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import frc.robot.utils.HolonomicController;
import frc.robot.utils.VisionPoseEstimator;
import frc.robot.utils.VisionPoseEstimator.VisionPoseEstimate;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.photonvision.simulation.VisionSystemSim;

public class Swerve extends TunerSwerveDrivetrain implements Subsystem, SelfChecked {
  // teleop requests
  private final RobotCentric _robotCentricRequest = new RobotCentric();
  private final FieldCentric _fieldCentricRequest = new FieldCentric();

  private final SwerveDriveBrake _brakeRequest = new SwerveDriveBrake();

  // auton request for choreo / pose controller
  private final ApplyFieldSpeeds _fieldSpeedsRequest = new ApplyFieldSpeeds();

  @Logged(name = "Holonomic Controller")
  private final HolonomicController _holonomicController =
      new HolonomicController(getKinematics().getModules());

  // for drive facing / follow-trajectory-facing: a fixed-timestep omega feedforward, damped so a
  // stale or discontinuous heading target doesn't cause a spike. The filter self-resets if it
  // hasn't been called in 2 seconds, so no explicit reset is needed when these commands start.
  private final TimeoutLinearFilter _omegaFeedforwardFilter =
      new TimeoutLinearFilter(
          LinearFilter.singlePoleIIR(0.1, Constants.robotPeriod.in(Seconds)), 2);
  private Rotation2d _previousRotationSetpoint = Rotation2d.kZero;

  private double _lastSimTime = 0;
  private Notifier _simNotifier;

  // faults and the table containing them
  private Set<Fault> _faults = new HashSet<Fault>();
  private FaultsTable _faultsTable =
      new FaultsTable(
          NetworkTableInstance.getDefault().getTable("SelfChecked"), getName() + " Faults");
  private boolean _hasError = false;

  private final SysIdSwerveTranslation _translationCharacterization = new SysIdSwerveTranslation();
  private final SysIdSwerveSteerGains _steerCharacterization = new SysIdSwerveSteerGains();
  private final SysIdSwerveRotation _rotationCharacterization = new SysIdSwerveRotation();

  private final SysIdRoutine _translationRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(4), // Reduce dynamic step voltage to 4 V to prevent brownout
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> setControl(_translationCharacterization.withVolts(output)), null, this));

  private final SysIdRoutine _steerRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // Use default ramp rate (1 V/s)
              Volts.of(7), // Use dynamic voltage of 7 V
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.Mechanism(
              volts -> setControl(_steerCharacterization.withVolts(volts)), null, this));

  private final SysIdRoutine _rotationRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              /* This is in radians per second², but SysId only supports "volts per second" */
              Volts.of(Math.PI / 6).per(Second),
              /* This is in radians per second, but SysId only supports "volts" */
              Volts.of(Math.PI),
              null, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> {
                // output is actually radians per second, but SysId only supports "volts"
                setControl(_rotationCharacterization.withRotationalRate(output.in(Volts)));
                // also log the requested output for SysId
                SignalLogger.writeDouble("rotational_rate", output.in(Volts));
              },
              null,
              this));

  @Logged(name = "Is Field Oriented")
  public boolean isFieldOriented = true;

  @Logged(name = "Is Open Loop")
  public boolean isOpenLoop = true;

  @Logged(name = "Ignore Vision Estimates")
  private boolean _ignoreVisionEstimates = false;

  private final List<VisionPoseEstimator> _cameras = List.of();

  private final List<VisionPoseEstimate> _newEstimates = new ArrayList<>();

  private final List<VisionPoseEstimate> _acceptedEstimates = new ArrayList<>();
  private final List<VisionPoseEstimate> _rejectedEstimates = new ArrayList<>();

  private final Set<Pose3d> _detectedTags = new HashSet<>();

  private final VisionSystemSim _visionSystemSim;

  private boolean _hasAppliedDriverPerspective = false;

  @Logged(name = "Defense Mode")
  private boolean _defenseMode = false;

  // entries stay null if the boot refresh failed, so we never apply factory-default limits
  private final CurrentLimitsConfigs[] _normalDriveLimits = new CurrentLimitsConfigs[4];
  private final CurrentLimitsConfigs[] _defenseDriveLimits = new CurrentLimitsConfigs[4];

  private final LinearFilter _vxFilter = LinearFilter.movingAverage(5);
  private final LinearFilter _vyFilter = LinearFilter.movingAverage(5);
  private final LinearFilter _omegaFilter = LinearFilter.movingAverage(5);

  @Logged(name = "Filtered Speeds")
  private ChassisVelocities _filteredSpeeds = new ChassisVelocities();

  /**
   * Creates a new Swerve.
   *
   * @param drivetrainConstants The CTRE {@link SwerveDrivetrainConstants}. These involve the CAN
   *     Bus name and the Pigeon Id.
   * @param moduleConstants The CTRE {@link SwerveModuleConstants}. The involve constants identical
   *     across all modules (PID constants, wheel radius, etc), and constants unique to each module
   *     (location, device ids, etc).
   */
  public Swerve(
      SwerveDrivetrainConstants drivetrainConstants,
      SwerveModuleConstants<?, ?, ?>... moduleConstants) {
    super(drivetrainConstants, SwerveConstants.odometryFrequency.in(Hertz), moduleConstants);

    // front modules see the most weight transfer under acceleration and are prone to slipping
    // before the rest of the chassis; give them a tighter stator current limit than tuner's
    // shared slip current so they don't overpower the rear modules under hard starts
    final var frontLeftDriveConfigurator = getModule(0).getDriveMotor().getConfigurator();
    final var frontRightDriveConfigurator = getModule(1).getDriveMotor().getConfigurator();

    final var currentLimitConfigs = new CurrentLimitsConfigs();

    CTREUtil.attempt(
        () -> frontLeftDriveConfigurator.refresh(currentLimitConfigs),
        getModule(0).getDriveMotor());
    currentLimitConfigs.StatorCurrentLimit = SwerveConstants.frontSlipCurrent.in(Amps);
    CTREUtil.attempt(
        () -> frontLeftDriveConfigurator.apply(currentLimitConfigs), getModule(0).getDriveMotor());

    CTREUtil.attempt(
        () -> frontRightDriveConfigurator.refresh(currentLimitConfigs),
        getModule(1).getDriveMotor());
    currentLimitConfigs.StatorCurrentLimit = SwerveConstants.frontSlipCurrent.in(Amps);
    CTREUtil.attempt(
        () -> frontRightDriveConfigurator.apply(currentLimitConfigs), getModule(1).getDriveMotor());

    // cached at boot so leaving defense restores exact per-module limits
    for (int i = 0; i < 4; i++) {
      final var motor = getModule(i).getDriveMotor();
      final var normal = new CurrentLimitsConfigs();
      final var defense = new CurrentLimitsConfigs();

      if (CTREUtil.attempt(() -> motor.getConfigurator().refresh(normal), motor)
          || CTREUtil.attempt(() -> motor.getConfigurator().refresh(defense), motor)) continue;

      defense.StatorCurrentLimit = SwerveConstants.defenseSlipCurrent.in(Amps);
      defense.SupplyCurrentLimit = SwerveConstants.defenseDriveSupplyLimit.in(Amps);

      _normalDriveLimits[i] = normal;
      _defenseDriveLimits[i] = defense;
    }

    _robotCentricRequest
        .withDeadband(SwerveConstants.translationalDeadband)
        .withRotationalDeadband(SwerveConstants.rotationalDeadband);

    _fieldCentricRequest
        .withDeadband(SwerveConstants.translationalDeadband)
        .withRotationalDeadband(SwerveConstants.rotationalDeadband);

    // closed loop vel always in auto
    _fieldSpeedsRequest.withDriveRequestType(DriveRequestType.Velocity);

    registerTelemetry(
        state -> {
          DogLog.log("Swerve/Pose", state.Pose);
          DogLog.log("Swerve/Raw Heading", state.RawHeading);
          DogLog.log("Swerve/Speeds", state.Speeds);
          DogLog.log("Swerve/Desired Speeds", getKinematics().toChassisVelocities(state.ModuleTargets));
          DogLog.log("Swerve/Module States", state.ModuleStates);
          DogLog.log("Swerve/Desired Module States", state.ModuleTargets);

          double totalDaqs = state.SuccessfulDaqs + state.FailedDaqs;
          totalDaqs = totalDaqs == 0 ? 1 : totalDaqs;

          DogLog.log("Swerve/Odometry Success %", state.SuccessfulDaqs / totalDaqs * 100);
          DogLog.log("Swerve/Odometry Period", state.OdometryPeriod);
        });

    SysId.displayRoutine("Swerve Translation", _translationRoutine);
    SysId.displayRoutine("Swerve Steer", _steerRoutine);
    SysId.displayRoutine("Swerve Rotation", _rotationRoutine);

    registerFallibles();

    if (Robot.isSimulation()) {
      startSimThread();

      _visionSystemSim = new VisionSystemSim("main");
      _visionSystemSim.addAprilTags(FieldConstants.tagLayout);

      _cameras.forEach(cam -> _visionSystemSim.addCamera(cam.getCameraSim(), cam.robotToCam));
    } else {
      _visionSystemSim = null;
    }
  }

  // COPIED FROM ADVANCED SUBSYSTEM

  /**
   * Returns the name of the command that's currently requiring this subsystem. Is "None" when the
   * command in null.
   */
  @Logged(name = "Current Command")
  public final String currentCommandName() {
    if (getCurrentCommand() != null) {
      return getCurrentCommand().getName();
    }

    return "None";
  }

  /** Adds a new fault under this subsystem. */
  public final void addFault(String description, FaultType faultType) {
    _hasError = (faultType == FaultType.ERROR);

    Fault fault = new Fault(description, faultType);

    DogLog.logFault(fault.toString(), null);

    _faults.add(fault);
    _faultsTable.set(_faults);
  }

  /** Clears this subsystem's faults. */
  public final void clearFaults() {
    _faults.clear();
    _faultsTable.set(_faults);

    _hasError = false;
  }

  /** Returns the faults belonging to this subsystem. */
  public final Set<Fault> getFaults() {
    return _faults;
  }

  /** Returns whether this subsystem contains the following fault. */
  public final boolean hasFault(String description, FaultType faultType) {
    return _faults.contains(new Fault(description, faultType));
  }

  /** Returns whether this subsystem has errors (has fault type of error). */
  @Logged(name = "Has Error")
  public final boolean hasError() {
    return _hasError;
  }

  /** Returns a full Command that self checks this Subsystem for pre-match. */
  public final Command fullSelfCheck() {
    Command selfCheck =
        sequence(runOnce(this::clearFaults), selfCheck().until(this::hasError))
            .withName(getName() + " Self Check");
    return selfCheck;
  }

  private void registerFallibles() {
    for (SwerveModule<TalonFX, TalonFX, CANcoder> module : getModules()) {
      FaultLogger.register(module.getDriveMotor());
      FaultLogger.register(module.getSteerMotor());
      FaultLogger.register(module.getEncoder());
    }

    FaultLogger.register(getPigeon2());
    FaultLogger.register(TunerConstants.kCANBus);
  }

  private void startSimThread() {
    _lastSimTime = Utils.getCurrentTimeSeconds();

    // Run simulation at a faster rate so PID gains behave more reasonably
    _simNotifier =
        new Notifier(
            () -> {
              final double currentTime = Utils.getCurrentTimeSeconds();
              double deltaTime = currentTime - _lastSimTime;
              _lastSimTime = currentTime;

              // use the measured time delta, get battery voltage from WPILib
              updateSimState(deltaTime, RobotController.getBatteryVoltage());
            });

    _simNotifier.setName("Swerve Sim Thread");
    _simNotifier.startPeriodic(1 / Constants.simNotifierFrequency.in(Hertz));
  }

  /** Toggles the field oriented boolean. */
  public Command toggleFieldOriented() {
    return brake()
        .withTimeout(0.5)
        .andThen(runOnce(() -> isFieldOriented = !isFieldOriented))
        .withName("Toggle Field Oriented");
  }

  /** Brakes the swerve drive (modules form an "X" formation). */
  public Command brake() {
    return run(() -> setControl(_brakeRequest)).withName("Brake");
  }

  /** Resets the heading to face away from the alliance wall. */
  public Command resetHeading() {
    return runOnce(
            () -> {
              Rotation2d rotation =
                  MatchState.getAlliance()
                      .map(
                          allianceColor ->
                              allianceColor == Alliance.RED ? Rotation2d.k180deg : Rotation2d.kZero)
                      .orElse(Rotation2d.kZero);

              resetPose(new Pose2d(getPose().getTranslation(), rotation));
            })
        .ignoringDisable(true)
        .withName("Reset Heading");
  }

  /**
   * Drives the chassis in teleop. Open loop / field oriented behavior is configured with {@link
   * #isOpenLoop} and {@link #isFieldOriented}.
   *
   * @param velX The x velocity in meters per second.
   * @param velY The y velocity in meters per second.
   * @param velOmega The rotational velocity in radians per second.
   */
  public Command drive(InputStream velX, InputStream velY, InputStream velOmega) {
    return run(() -> {
          if (isFieldOriented) {
            setControl(
                _fieldCentricRequest
                    .withVelocityX(velX.get())
                    .withVelocityY(velY.get())
                    .withRotationalRate(velOmega.get())
                    .withDriveRequestType(
                        isOpenLoop ? DriveRequestType.OpenLoopVoltage : DriveRequestType.Velocity));
          } else {
            setControl(
                _robotCentricRequest
                    .withVelocityX(velX.get())
                    .withVelocityY(velY.get())
                    .withRotationalRate(velOmega.get())
                    .withDriveRequestType(
                        isOpenLoop ? DriveRequestType.OpenLoopVoltage : DriveRequestType.Velocity));
          }
        })
        .withName("Drive");
  }

  /**
   * Drives the chassis in teleop, with the chassis fixed at a supplied heading. Open loop / field
   * oriented behavior is configured with {@link #isOpenLoop} and {@link #isFieldOriented}.
   *
   * @param velX The x velocity in meters per second.
   * @param velY The y velocity in meters per second.
   * @param heading The heading the chassis should drive at.
   */
  public Command driveFacing(InputStream velX, InputStream velY, Supplier<Rotation2d> heading) {
    return drive(
            velX,
            velY,
            () -> {
              double omegaFeedforward =
                  MathUtil.inputModulus(
                          heading.get().getRadians() - _previousRotationSetpoint.getRadians(),
                          -Math.PI,
                          Math.PI)
                      / Constants.robotPeriod.in(Seconds);

              // filter out spikes in heading.get() derivative
              omegaFeedforward = _omegaFeedforwardFilter.calculate(omegaFeedforward);
              _previousRotationSetpoint = heading.get();

              return _holonomicController.calculate(
                          new Pose2d(getPose().getTranslation(), heading.get()), getPose())
                      .omega
                  + omegaFeedforward;
            })
        .beforeStarting(
            runOnce(
                () -> {
                  isOpenLoop = false;

                  _holonomicController.useFilteringHeading(true);
                }))
        .withName("Drive Facing");
  }

  /**
   * Sets the chassis state to the given {@link SwerveSample} for trajectory following.
   *
   * @param sample The SwerveSample.
   */
  public void followTrajectory(SwerveSample sample) {
    _holonomicController.useFilteringTranslation(false);
    _holonomicController.useFilteringHeading(false);

    ChassisVelocities desiredSpeeds = sample.getChassisVelocities();
    Pose2d desiredPose = sample.getPose();

    desiredSpeeds = _holonomicController.calculate(desiredSpeeds, desiredPose, getPose());

    setControl(
        _fieldSpeedsRequest
            .withSpeeds(desiredSpeeds)
            .withWheelForceFeedforwardsX(sample.moduleForcesX())
            .withWheelForceFeedforwardsY(sample.moduleForcesY()));
  }

  /**
   * Sets the chassis state to the given {@link SwerveSample} for trajectory following. Omega is
   * overriden by the omega generated from the holonomic controller to follow the supplied heading.
   *
   * @param sample The SwerveSample.
   * @param heading Heading to follow.
   */
  public void followTrajectoryFacing(SwerveSample sample, Rotation2d heading) {
    _holonomicController.useFilteringTranslation(false);
    _holonomicController.useFilteringHeading(true);

    ChassisVelocities desiredSpeeds = sample.getChassisVelocities();

    desiredSpeeds.omega =
        MathUtil.inputModulus(
                heading.getRadians() - _previousRotationSetpoint.getRadians(), -Math.PI, Math.PI)
            / Constants.robotPeriod.in(Seconds);

    // filter out spikes in heading derivative
    desiredSpeeds.omega =
        _omegaFeedforwardFilter.calculate(desiredSpeeds.omega);
    _previousRotationSetpoint = heading;

    desiredSpeeds =
        _holonomicController.calculate(
            desiredSpeeds, new Pose2d(sample.x, sample.y, heading), getPose());

    // assume shot heading second deriv is low (and choreo accel is low) and set alpha to 0
    Feedforwards sampleLinearForces =
        _holonomicController.getWheelForceCalculator().calculate(sample.ax, sample.ay, 0);

    setControl(
        _fieldSpeedsRequest
            .withSpeeds(desiredSpeeds)
            .withWheelForceFeedforwardsX(sampleLinearForces.x_newtons)
            .withWheelForceFeedforwardsY(sampleLinearForces.y_newtons));
  }

  /** Drives the robot in a straight line to some given goal pose. */
  public Command driveTo(Pose2d goalPose) {
    return driveTo(() -> goalPose);
  }

  /** Drives the robot in a straight line to some given goal pose. */
  public Command driveTo(Supplier<Pose2d> goalPose) {
    return run(() -> {
          _holonomicController.nextSetpoint(getHeading());

          ChassisVelocities desiredSpeeds =
              _holonomicController.calculate(
                  _holonomicController.getSetpointSpeeds(),
                  _holonomicController.getSetpointPose(),
                  getPose());

          setControl(
              _fieldSpeedsRequest
                  .withSpeeds(desiredSpeeds)
                  .withWheelForceFeedforwardsX(_holonomicController.getWheelForces().x_newtons)
                  .withWheelForceFeedforwardsY(_holonomicController.getWheelForces().y_newtons));
        })
        .beforeStarting(
            () -> {
              _holonomicController.useFilteringTranslation(false);
              _holonomicController.useFilteringHeading(false);

              _holonomicController.reset(
                  getPose(),
                  goalPose.get(),
                  ChassisVelocities.fromRobotRelativeSpeeds(getChassisVelocities(), getHeading()));
            })
        .until(_holonomicController::isFinished)
        .withName("Drive To");
  }

  /** Wrapper for getting estimated pose. */
  public Pose2d getPose() {
    return getState().Pose;
  }

  /** Wrapper for getting estimated heading. */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /** Returns the robot's estimated rotation at the given timestamp (FPGA time). */
  public Rotation2d getHeadingAtTime(double timestamp) {
    return samplePoseAt(Utils.fpgaToCurrentTime(timestamp)).orElse(getPose()).getRotation();
  }

  /** Wrapper for getting current robot-relative chassis speeds. */
  public ChassisVelocities getChassisVelocities() {
    return getState().Speeds;
  }

  /** Moving-average chassis speeds (robot-relative), for consumers that want less noise. */
  public ChassisVelocities getFilteredChassisVelocities() {
    return _filteredSpeeds;
  }

  /** Swaps drive motor current limits (stator and supply) and driver speed scales. */
  public void setDefenseMode(boolean enabled) {
    _defenseMode = enabled;

    var limits = enabled ? _defenseDriveLimits : _normalDriveLimits;

    for (int i = 0; i < 4; i++) {
      final var motor = getModule(i).getDriveMotor();
      // skip unreachable motors: each failed apply blocks the main loop up to 0.5 s
      if (limits[i] == null || !motor.isConnected()) continue;

      final var config = limits[i];
      CTREUtil.attempt(() -> motor.getConfigurator().apply(config), motor);
    }
  }

  /** Whether defense mode (reduced speed, defense current limits) is active. */
  public boolean isDefenseMode() {
    return _defenseMode;
  }

  /** Driver full-stick translational velocity in m/s. */
  public double getDriverTranslationalVelocity() {
    return (_defenseMode
            ? SwerveConstants.defenseTranslationalVelocity
            : SwerveConstants.driverTranslationalVelocity)
        .in(MetersPerSecond);
  }

  /** Driver full-stick angular velocity in rad/s. */
  public double getDriverAngularVelocity() {
    return (_defenseMode
            ? SwerveConstants.defenseAngularVelocity
            : SwerveConstants.driverAngularVelocity)
        .in(RadiansPerSecond);
  }

  // updates pose estimator with vision
  private void updateVisionPoseEstimates() {
    _newEstimates.clear();

    _acceptedEstimates.clear();
    _rejectedEstimates.clear();

    _detectedTags.clear();

    for (VisionPoseEstimator cam : _cameras) {
      cam.update();

      var estimates = cam.getNewEstimates();

      // add estimates to arrays and update detected tags
      estimates.forEach(
          (estimate) -> {
            // add all detected tag poses
            for (int id : estimate.detectedTags()) {
              FieldConstants.tagLayout.getTagPose(id).ifPresent(pose -> _detectedTags.add(pose));
            }

            // add robot poses to their corresponding arrays
            if (estimate.isValid()) _acceptedEstimates.add(estimate);
            else _rejectedEstimates.add(estimate);
          });

      _newEstimates.addAll(_acceptedEstimates);
      _newEstimates.addAll(_rejectedEstimates);
    }
  }

  @Override
  public void periodic() {
    DogLog.time("Timing/Swerve/periodic()");

    updateVisionPoseEstimates();

    var speeds = getState().Speeds;
    _filteredSpeeds =
        new ChassisVelocities(
            _vxFilter.calculate(speeds.vx),
            _vyFilter.calculate(speeds.vy),
            _omegaFilter.calculate(speeds.omega));

    if (!_hasAppliedDriverPerspective || RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              allianceColor -> {
                setOperatorPerspectiveForward(
                    allianceColor == Alliance.RED ? Rotation2d.k180deg : Rotation2d.kZero);

                _hasAppliedDriverPerspective = true;
              });
    }

    DogLog.log(
        "Swerve/Accepted Estimates",
        _acceptedEstimates.stream().map(VisionPoseEstimate::pose).toArray(Pose3d[]::new));
    DogLog.log(
        "Swerve/Rejected Estimates",
        _rejectedEstimates.stream().map(VisionPoseEstimate::pose).toArray(Pose3d[]::new));

    DogLog.log("Swerve/Detected Tags", _detectedTags.toArray(Pose3d[]::new));

    if (!_ignoreVisionEstimates) {
      _acceptedEstimates.sort(VisionPoseEstimate.sorter);

      _acceptedEstimates.forEach(
          (e) -> {
            var stdDevs = e.stdDevs();
            addVisionMeasurement(
                e.pose().toPose2d(),
                Utils.fpgaToCurrentTime(e.timestamp()),
                VecBuilder.fill(stdDevs[0], stdDevs[1], stdDevs[2]));
          });
    }

    DogLog.log(getName() + "/Current Command", currentCommandName());
    DogLog.log(getName() + "/Has Error", _hasError);

    DogLog.timeEnd("Timing/Swerve/periodic()");
  }

  @Override
  public void simulationPeriodic() {
    _visionSystemSim.update(getPose());
  }

  /** Calculates the chassis MOI given angular chassis kA in volts/rad/s^2 per each module. */
  public Command calculateMOI() {
    // volts/rad/s^2 for each individual drive motor in the correct order
    final DoubleArraySubscriber angularkAPerModule =
        DogLog.tunable("Calculator/Angular kA Per Module", new double[4]);

    final DCMotor driveMotor = MotorConstants.krakenX60;

    return Commands.runOnce(
            () -> {
              double chassisTorque = 0;

              for (int module = 0; module < 4; module++) {
                double moduleToCenter = getModuleLocations()[module].getNorm();
                double moduleForce =
                    driveMotor.getTorque(driveMotor.getCurrent(0, angularkAPerModule.get()[module]))
                        * TunerConstants.FrontLeft.DriveMotorGearRatio
                        / TunerConstants.FrontLeft.WheelRadius;

                chassisTorque += moduleForce * moduleToCenter;
              }

              double MOI = chassisTorque; // since α = 1, I = τ

              FaultLogger.report("Chassis MOI: " + MOI, FaultType.INFO);
            })
        .ignoringDisable(true)
        .withName("Calculate Chassis MOI");
  }

  /**
   * Calculate the drive motor max speed and torque accounting for pose PID headroom and stator
   * current limit.
   */
  public Command calculateMotorMaxSpeedAndTorque() {
    // percentage of max achievable speed and torque, leaving headroom for pose PID
    final DoubleSubscriber headroom = DogLog.tunable("Calculator/Headroom", .8);

    final DCMotor driveMotor = MotorConstants.krakenX60;

    final CurrentLimitsConfigs currentLimitsConfigs = new CurrentLimitsConfigs();

    return Commands.runOnce(
            () -> {
              double maxSpeed =
                  Units.radiansPerSecondToRotationsPerMinute(
                      driveMotor.freeSpeedRadPerSec * headroom.get());

              double maxTorque = 0;

              for (var module : getModules()) {
                var failed =
                    CTREUtil.attempt(
                        () ->
                            module.getDriveMotor().getConfigurator().refresh(currentLimitsConfigs),
                        module.getDriveMotor());

                if (failed) {
                  FaultLogger.report(
                      "Failed to calculate motor max torque! Make sure all drive motors are connected.",
                      FaultType.ERROR);
                  return;
                }

                maxTorque +=
                    driveMotor.getTorque(currentLimitsConfigs.StatorCurrentLimit) * headroom.get();
              }

              maxTorque /= 4;

              FaultLogger.report(
                  "Motor Max Speed (rpm): " + maxSpeed + ", Motor Max Torque: " + maxTorque,
                  FaultType.INFO);
            })
        .ignoringDisable(true)
        .withName("Calculate Motor Max Speed And Torque");
  }

  // returns the distance traveled by each individual drive wheel in radians
  private double[] getWheelDistancesRadians() {
    SwerveModulePosition[] positions = getState().ModulePositions;

    double[] distances = new double[4];

    for (int i = 0; i < getModules().length; i++) {
      // radians = (meters / radius)
      distances[i] = positions[i].distanceMeters / TunerConstants.FrontLeft.WheelRadius;
    }

    return distances;
  }

  private class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.kZero;
    double gyroDelta = 0.0;
  }

  /** Measures the robot's wheel radius by spinning in a circle. */
  public Command wheelRadiusCharacterization() {
    final Distance driveRadius =
        Meters.of(
            Math.sqrt(
                Math.pow(TunerConstants.FrontLeft.LocationX, 2)
                    + Math.pow(TunerConstants.FrontLeft.LocationY, 2)));

    final AngularAcceleration angularAcceleration = RadiansPerSecondPerSecond.of(0.05);
    final AngularVelocity angularVelocity = RadiansPerSecond.of(0.25);

    SlewRateLimiter limiter =
        new SlewRateLimiter(angularAcceleration.in(RadiansPerSecondPerSecond));
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
            // Drive control sequence
            Commands.sequence(
                // Reset acceleration limiter
                Commands.runOnce(
                    () -> {
                      limiter.reset(0.0);
                    }),

                // Turn in place, accelerating up to full speed
                run(
                    () -> {
                      double speed = limiter.calculate(angularVelocity.in(RadiansPerSecond));
                      setControl(_fieldSpeedsRequest.withSpeeds(new ChassisVelocities(0, 0, speed)));
                    })),

            // Measurement sequence
            Commands.sequence(
                // Wait for modules to fully orient before starting measurement
                Commands.waitSeconds(1.5),

                // Record starting measurement
                Commands.runOnce(
                    () -> {
                      state.positions = getWheelDistancesRadians();
                      state.lastAngle = getHeading();
                      state.gyroDelta = 0.0;
                    }),

                // Update gyro delta
                Commands.run(
                        () -> {
                          var rotation = getHeading();
                          state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                          state.lastAngle = rotation;
                        })

                    // When cancelled, calculate and print results
                    .finallyDo(
                        () -> {
                          double[] positions = getWheelDistancesRadians();
                          double wheelDelta = 0.0;
                          for (int i = 0; i < 4; i++) {
                            wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                          }
                          double wheelRadius =
                              (state.gyroDelta * driveRadius.in(Meters)) / wheelDelta;

                          FaultLogger.report(
                              "Wheel Radius Inches: " + Units.metersToInches(wheelRadius),
                              FaultType.INFO);
                        })))
        .withName("Wheel Radius Characterization");
  }

  private Command selfCheckModule(String name, SwerveModule<TalonFX, TalonFX, CANcoder> module) {
    return shiftSequence();
  }

  @Override
  public Command selfCheck() {
    return shiftSequence(
        // check all modules individually
        selfCheckModule("Front Left", getModule(0)),
        selfCheckModule("Front Right", getModule(1)),
        selfCheckModule("Back Left", getModule(2)),
        selfCheckModule("Back Right", getModule(3)));
  }

  @Override
  public void close() {
    super.close();

    _cameras.forEach(c -> c.close());

    _simNotifier.close();
  }
}
