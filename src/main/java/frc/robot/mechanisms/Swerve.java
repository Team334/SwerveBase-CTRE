// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.mechanisms;

import static org.wpilib.units.Units.*;

import choreo.trajectory.SwerveSample;
import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveControlParameters;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.*;
import com.ctre.phoenix6.swerve.utility.WheelForceCalculator.Feedforwards;
import dev.doglog.DogLog;
import frc.lib.InputStream;
import frc.lib.SysId;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable;
import frc.lib.fault.FaultsTable.Fault;
import frc.lib.fault.FaultsTable.FaultType;
import frc.lib.math.TimeoutLinearFilter;
import frc.lib.mechanism.SelfChecked;
import frc.lib.util.CTREUtil;
import frc.robot.Constants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.Robot;
import frc.robot.generated.TunerConstants;
import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;
import frc.robot.utils.FieldFrame;
import frc.robot.utils.HolonomicController;
import frc.robot.utils.LimelightCamera;
import frc.robot.utils.VisionPoseEstimator;
import frc.robot.utils.VisionPoseEstimator.VisionPoseEstimate;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.Supplier;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.epilogue.Logged;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.hardware.imu.OnboardIMU.MountOrientation;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

/**
 * The CTRE swerve drivetrain as a Commands v3 mechanism: driver/auto/characterization commands,
 * odometry fused with PhotonVision, fault checks and simulation.
 *
 * <p>It extends CTRE's drivetrain, so it implements {@link frc.lib.mechanism.SelfChecked} (a {@code
 * Mechanism}) instead of extending {@link frc.lib.mechanism.AdvancedMechanism}; the fault methods
 * below are copied from there. Call {@link #periodic()} from {@code robotPeriodic()}.
 */
public class Swerve extends TunerSwerveDrivetrain implements SelfChecked {
  // teleop requests
  private final RobotCentric _robotCentricRequest = new RobotCentric();
  private final FieldCentric _fieldCentricRequest = new FieldCentric();

  private final SwerveDriveBrake _brakeRequest = new SwerveDriveBrake();

  // auton request for choreo / pose controller
  private final ApplyFieldVelocity _fieldSpeedsRequest = new ApplyFieldVelocity();

  @Logged(name = "Holonomic Controller")
  private final HolonomicController _holonomicController =
      new HolonomicController(getKinematics().getModules());

  // for drive facing / follow-trajectory-facing: a fixed-timestep omega feedforward, damped so a
  // stale or discontinuous heading target doesn't cause a spike. The filter self-resets if it
  // hasn't been called in 2 seconds, so no explicit reset is needed when these commands start.
  private final TimeoutLinearFilter _omegaFeedforwardFilter =
      new TimeoutLinearFilter(
          LinearFilter.singlePoleIIR(0.1, Constants.robotPeriod.in(Seconds)), 2);
  private Rotation2d _previousRotationSetpoint = Rotation2d.ZERO;

  private double _lastSimTime = 0;
  private Notifier _simNotifier;

  // faults and the table containing them
  private Set<Fault> _faults = new HashSet<Fault>();
  private FaultsTable _faultsTable = new FaultsTable(getName() + " Faults");
  private boolean _hasError = false;

  // calculator tunables, created once: OpModes rebuild the calculator commands on every
  // selection, and a second publish of the same key leaves an unbound tunable at its default
  // volts/rad/s^2 for each individual drive motor in the correct order
  private final Tunable<double[]> _angularkAPerModule =
      DogLog.tunable("Calculator/Angular kA Per Module", new double[4]);
  // percentage of max achievable speed and torque, leaving headroom for pose PID
  private final TunableDouble _headroom = DogLog.tunable("Calculator/Headroom", .8);

  private final SysIdSwerveTranslationTorqueCurrent _translationCharacterization =
      new SysIdSwerveTranslationTorqueCurrent();
  private final SysIdSwerveSteerGains _steerCharacterization = new SysIdSwerveSteerGains();
  private final SysIdSwerveRotation _rotationCharacterization = new SysIdSwerveRotation();

  // v3 SysIdRoutine logs the same state strings as 2026 ("quasistatic-forward", ...), so the
  // CTRE SignalLogger flow is unchanged. TODO: on the first real run, confirm the Phoenix 26.70
  // hoot -> wpilog export loads in the 2027 SysId app (not testable in sim).
  // Drive closes its loop in TorqueCurrentFOC, so translation is characterized in amps: in the
  // SysId app pick "torque_current_amps" (or a drive motor's TorqueCurrent) as the "voltage".
  private final SysIdRoutine _translationRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              // Torque current is constant acceleration, so the timeout caps travel. Per amp: 4
              // modules * 0.0191 Nm/A * 6.03 gearing / 0.0494 m wheel / 60.6 kg ~= 0.154 m/s^2.
              // Ignoring friction, 3 s travels ~2.1 m quasistatic (ramp to 9 A) and ~3.5 m
              // dynamic (5 A step): clear about 4 m. TODO: recheck if the robot's mass or gearing
              // changes
              /* This is in amps per second, but SysId only supports "volts per second" */
              Volts.of(3).per(Second),
              /* This is in amps, but SysId only supports "volts" */
              Volts.of(5),
              Seconds.of(3),
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.SysIdMechanism(
              output -> {
                // output is actually amps, but SysId only supports "volts"
                setControl(_translationCharacterization.withAmps(output.in(Volts)));
                SignalLogger.writeDouble("torque_current_amps", output.in(Volts));
              },
              null,
              this));

  private final SysIdRoutine _steerRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              SysIdRoutine.Config.DEFAULT_RAMP_RATE, // Use default ramp rate (1 V/s)
              Volts.of(7), // Use dynamic voltage of 7 V
              SysIdRoutine.Config.DEFAULT_TIMEOUT, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.SysIdMechanism(
              volts -> setControl(_steerCharacterization.withVolts(volts)), null, this));

  private final SysIdRoutine _rotationRoutine =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              /* This is in radians per second², but SysId only supports "volts per second" */
              Volts.of(Math.PI / 6).per(Second),
              /* This is in radians per second, but SysId only supports "volts" */
              Volts.of(Math.PI),
              SysIdRoutine.Config.DEFAULT_TIMEOUT, // Use default timeout (10 s)
              // Log state with SignalLogger class
              state -> SignalLogger.writeString("state", state.toString())),
          new SysIdRoutine.SysIdMechanism(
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

  @Logged(name = VisionConstants.frontCamName)
  private final VisionPoseEstimator _frontCam =
      VisionPoseEstimator.buildFromConstants(VisionConstants.frontCam, this::getHeadingAtTime);

  @Logged(name = VisionConstants.backCamName)
  private final VisionPoseEstimator _backCam =
      VisionPoseEstimator.buildFromConstants(VisionConstants.backCam, this::getHeadingAtTime);

  private final List<VisionPoseEstimator> _cameras = List.of(_frontCam, _backCam);

  // optional; empty when the robot has no Limelight
  private final List<LimelightCamera> _limelights =
      VisionConstants.limelights.stream()
          .map(c -> new LimelightCamera(c, FieldConstants.field))
          .toList();

  private final List<VisionPoseEstimate> _acceptedEstimates = new ArrayList<>();
  private final List<VisionPoseEstimate> _rejectedEstimates = new ArrayList<>();

  private final Set<Pose3d> _detectedTags = new HashSet<>();

  private final VisionSystemSim _visionSystemSim;

  private boolean _hasAppliedDriverPerspective = false;

  // full-stick driver speeds; each teleop OpMode sets its own in start(). Starts at the safer
  // testing caps so nothing drives at comp speed by accident.
  @Logged(name = "Driver Translational Velocity")
  private double _driverTranslationalVelocity =
      SwerveConstants.testingTranslationalVelocity.in(MetersPerSecond);

  @Logged(name = "Driver Angular Velocity")
  private double _driverAngularVelocity =
      SwerveConstants.testingAngularVelocity.in(RadiansPerSecond);

  private final LinearFilter _vxFilter = LinearFilter.movingAverage(5);
  private final LinearFilter _vyFilter = LinearFilter.movingAverage(5);
  private final LinearFilter _omegaFilter = LinearFilter.movingAverage(5);

  @Logged(name = "Filtered Speeds")
  private ChassisVelocities _filteredSpeeds = new ChassisVelocities();

  // SystemCore's built-in IMU, logged beside the Pigeon to compare drift; not fused.
  // TODO: set the MountOrientation to how SystemCore is mounted on the robot
  private final OnboardIMU _onboardImu = new OnboardIMU(MountOrientation.FLAT);
  private double _lastOnboardYaw = Double.NaN; // rad, as the IMU reports it
  private double _onboardYawTotal = 0; // rad, unwrapped since boot
  private double _pigeonStartYaw = 0; // deg, Pigeon yaw is already continuous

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
          DogLog.log("Swerve/Speeds", state.Velocity);
          DogLog.log(
              "Swerve/Desired Speeds", getKinematics().toChassisVelocities(state.ModuleTargets));
          DogLog.log("Swerve/Module States", state.ModuleVelocities);
          DogLog.log("Swerve/Desired Module States", state.ModuleTargets);

          double totalDaqs = state.SuccessfulDaqs + state.FailedDaqs;
          totalDaqs = totalDaqs == 0 ? 1 : totalDaqs;

          DogLog.log("Swerve/Odometry Success %", state.SuccessfulDaqs / totalDaqs * 100);
          DogLog.log("Swerve/Odometry Period", state.OdometryPeriod);
        });

    registerFallibles();

    if (Robot.isSimulation()) {
      startSimThread();

      _visionSystemSim = new VisionSystemSim("main");
      _visionSystemSim.addAprilTags(FieldConstants.field);

      _cameras.forEach(cam -> _visionSystemSim.addCamera(cam.getCameraSim(), cam.robotToCam));
    } else {
      _visionSystemSim = null;
    }
  }

  // COPIED FROM ADVANCED MECHANISM

  /**
   * Returns the name of the command that's currently requiring this mechanism. Is "None" when the
   * command in null.
   */
  @Logged(name = "Current Command")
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
  @Logged(name = "Has Error")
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
    return run(co -> {
          co.await(brake().withTimeout(Seconds.of(0.5)));
          isFieldOriented = !isFieldOriented;
        })
        .named("Toggle Field Oriented");
  }

  /** Brakes the swerve drive (modules form an "X" formation). */
  public Command brake() {
    return runRepeatedly(() -> setControl(_brakeRequest)).named("Brake");
  }

  /** Resets the heading to face away from the alliance wall. */
  public Command resetHeading() {
    // no requirements so it runs while disabled
    return Command.noRequirements(
            co -> {
              Rotation2d rotation =
                  FieldFrame.operatorForward(MatchState.getAlliance().orElse(Alliance.BLUE));

              resetPose(new Pose2d(getPose().getTranslation(), rotation));
            })
        .named("Reset Heading");
  }

  /**
   * Drives the chassis in teleop, always open loop. Field oriented behavior is configured with
   * {@link #isFieldOriented}.
   *
   * @param velX The x velocity in meters per second.
   * @param velY The y velocity in meters per second.
   * @param velOmega The rotational velocity in radians per second.
   */
  public Command drive(InputStream velX, InputStream velY, InputStream velOmega) {
    return run(co -> {
          // TODO: once the TorqueCurrentFOC drive gains are tuned, consider closed loop here too
          // (false) so teleop and auto drive the same way; with untuned gains it wouldn't move
          isOpenLoop = true;

          driveLoop(co, velX, velY, velOmega);
        })
        .named("Drive");
  }

  // shared by drive and driveFacing, which set isOpenLoop differently before entering it
  private void driveLoop(Coroutine co, InputStream velX, InputStream velY, InputStream velOmega) {
    while (true) {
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

      co.yield();
    }
  }

  /**
   * Drives the chassis in teleop, closed loop, with the chassis fixed at a supplied heading. Field
   * oriented behavior is configured with {@link #isFieldOriented}.
   *
   * @param velX The x velocity in meters per second.
   * @param velY The y velocity in meters per second.
   * @param heading The heading the chassis should drive at.
   */
  public Command driveFacing(InputStream velX, InputStream velY, Supplier<Rotation2d> heading) {
    return run(co -> {
          isOpenLoop = false;

          _holonomicController.useFilteringHeading(true);

          driveLoop(
              co,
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
              });
        })
        .named("Drive Facing");
  }

  /**
   * Sets the chassis state to the given {@link SwerveSample} for trajectory following.
   *
   * @param sample The SwerveSample.
   */
  public void followTrajectory(SwerveSample sample) {
    _holonomicController.useFilteringTranslation(false);
    _holonomicController.useFilteringHeading(false);

    ChassisVelocities desiredSpeeds = sample.getChassisSpeeds();
    Pose2d desiredPose = sample.getPose();

    desiredSpeeds = _holonomicController.calculate(desiredSpeeds, desiredPose, getPose());

    setControl(
        _fieldSpeedsRequest
            .withVelocity(desiredSpeeds)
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

    ChassisVelocities desiredSpeeds = sample.getChassisSpeeds();

    desiredSpeeds.omega =
        MathUtil.inputModulus(
                heading.getRadians() - _previousRotationSetpoint.getRadians(), -Math.PI, Math.PI)
            / Constants.robotPeriod.in(Seconds);

    // filter out spikes in heading derivative
    desiredSpeeds.omega = _omegaFeedforwardFilter.calculate(desiredSpeeds.omega);
    _previousRotationSetpoint = heading;

    desiredSpeeds =
        _holonomicController.calculate(
            desiredSpeeds, new Pose2d(sample.x, sample.y, heading), getPose());

    // assume shot heading second deriv is low (and choreo accel is low) and set alpha to 0
    Feedforwards sampleLinearForces =
        _holonomicController
            .getWheelForceCalculator()
            .calculate(new ChassisAccelerations(sample.ax, sample.ay, 0));

    setControl(
        _fieldSpeedsRequest
            .withVelocity(desiredSpeeds)
            .withWheelForceFeedforwardsX(sampleLinearForces.x_newtons)
            .withWheelForceFeedforwardsY(sampleLinearForces.y_newtons));
  }

  /** Drives the robot in a straight line to some given goal pose. */
  public Command driveTo(Pose2d goalPose) {
    return driveTo(() -> goalPose);
  }

  /** Drives the robot in a straight line to some given goal pose. */
  public Command driveTo(Supplier<Pose2d> goalPose) {
    return run(co -> {
          _holonomicController.useFilteringTranslation(false);
          _holonomicController.useFilteringHeading(false);

          _holonomicController.reset(
              getPose(), goalPose.get(), getChassisVelocities().toFieldRelative(getHeading()));

          while (true) {
            _holonomicController.nextSetpoint(getHeading());

            ChassisVelocities desiredSpeeds =
                _holonomicController.calculate(
                    _holonomicController.getSetpointSpeeds(),
                    _holonomicController.getSetpointPose(),
                    getPose());

            setControl(
                _fieldSpeedsRequest
                    .withVelocity(desiredSpeeds)
                    .withWheelForceFeedforwardsX(_holonomicController.getWheelForces().x_newtons)
                    .withWheelForceFeedforwardsY(_holonomicController.getWheelForces().y_newtons));

            // checked after the setpoint step, same tick, like the old until()
            if (_holonomicController.isFinished()) break;

            co.yield();
          }
        })
        .named("Drive To");
  }

  /** Wrapper for getting estimated pose. */
  public Pose2d getPose() {
    return getState().Pose;
  }

  /** Wrapper for getting estimated heading. */
  public Rotation2d getHeading() {
    return getPose().getRotation();
  }

  /** Returns the robot's estimated rotation at the given timestamp (HAL monotonic time). */
  public Rotation2d getHeadingAtTime(double timestamp) {
    return samplePoseAt(fpgaToCurrentTime(timestamp)).orElse(getPose()).getRotation();
  }

  // shortcut: Phoenix 26.70 dropped Utils.fpgaToCurrentTime; this is its 2026 non-replay branch
  // (the isReplay() branch is dropped) with Timer.getFPGATimestamp() -> getMonotonicTimestamp().
  // Verify the epochs on SystemCore hardware.
  private static double fpgaToCurrentTime(double fpgaTimeSeconds) {
    return (Utils.getCurrentTimeSeconds() - Timer.getMonotonicTimestamp()) + fpgaTimeSeconds;
  }

  /** Wrapper for getting current robot-relative chassis speeds. */
  public ChassisVelocities getChassisVelocities() {
    return getState().Velocity;
  }

  /** Moving-average chassis speeds (robot-relative), for consumers that want less noise. */
  public ChassisVelocities getFilteredChassisVelocities() {
    return _filteredSpeeds;
  }

  /** Sets the driver's full-stick speeds. Teleop OpModes call this from start(). */
  public void setDriverVelocities(LinearVelocity translational, AngularVelocity angular) {
    _driverTranslationalVelocity = translational.in(MetersPerSecond);
    _driverAngularVelocity = angular.in(RadiansPerSecond);
  }

  /** Runs one SysId test for the drive motors. */
  public Command translationSysId(SysId.Test test) {
    return SysId.test("Swerve Translation", _translationRoutine, test);
  }

  /** Runs one SysId test for the steer motors. */
  public Command steerSysId(SysId.Test test) {
    return SysId.test("Swerve Steer", _steerRoutine, test);
  }

  /** Runs one SysId test for chassis rotation. */
  public Command rotationSysId(SysId.Test test) {
    return SysId.test("Swerve Rotation", _rotationRoutine, test);
  }

  /** Driver full-stick translational velocity in m/s. */
  public double getDriverTranslationalVelocity() {
    return _driverTranslationalVelocity;
  }

  /** Driver full-stick angular velocity in rad/s. */
  public double getDriverAngularVelocity() {
    return _driverAngularVelocity;
  }

  // updates pose estimator with vision
  private void updateVisionPoseEstimates() {
    _acceptedEstimates.clear();
    _rejectedEstimates.clear();

    _detectedTags.clear();

    for (VisionPoseEstimator cam : _cameras) {
      cam.update();
      collectEstimates(cam.getNewEstimates());
    }

    for (LimelightCamera ll : _limelights) {
      ll.update(getHeading(), getState().Velocity.omega);
      collectEstimates(ll.getNewEstimates());
    }
  }

  // sorts a camera's new estimates into accepted/rejected and records the tags they saw
  private void collectEstimates(List<VisionPoseEstimate> estimates) {
    for (var estimate : estimates) {
      for (int id : estimate.detectedTags()) {
        FieldConstants.field.getTagPose(id).ifPresent(pose -> _detectedTags.add(pose));
      }

      if (estimate.isValid()) _acceptedEstimates.add(estimate);
      else _rejectedEstimates.add(estimate);
    }
  }

  /**
   * Whether vision may correct heading: only from a solve that found it independently (2+ tags;
   * single-tag and MegaTag2 headings are our own gyro fed back), and only while disabled or nearly
   * still. Raw speeds catch motion starting, filtered speeds catch the blur just after stopping.
   */
  static boolean visionMayCorrectHeading(
      VisionPoseEstimate estimate,
      boolean disabled,
      ChassisVelocities rawSpeeds,
      ChassisVelocities filteredSpeeds) {
    if (estimate.detectedTags().length < 2) return false;
    if (disabled) return true;
    return isNearlyStill(rawSpeeds) && isNearlyStill(filteredSpeeds);
  }

  private static boolean isNearlyStill(ChassisVelocities speeds) {
    return Math.hypot(speeds.vx, speeds.vy)
            < VisionConstants.headingMaxLinearVelocity.in(MetersPerSecond)
        && Math.abs(speeds.omega) < VisionConstants.headingMaxAngularVelocity.in(RadiansPerSecond);
  }

  // logs the SystemCore IMU next to the Pigeon. The IMU's yaw wrap isn't documented, so full turns
  // are counted here from wrapped per-loop deltas.
  private void logOnboardImu() {
    double yaw = _onboardImu.getYawRadians();
    // refreshes the Java-side signal; CTRE's odometry thread only refreshes its own copy
    double pigeonYaw = getPigeon2().getYaw().getValueAsDouble();

    if (Double.isNaN(_lastOnboardYaw)) _pigeonStartYaw = pigeonYaw;
    else _onboardYawTotal += MathUtil.angleModulus(yaw - _lastOnboardYaw);

    _lastOnboardYaw = yaw;

    double onboardTurned = Math.toDegrees(_onboardYawTotal);
    double pigeonTurned = pigeonYaw - _pigeonStartYaw;

    DogLog.log("Swerve/Onboard IMU/Yaw (deg)", Math.toDegrees(yaw));
    DogLog.log("Swerve/Onboard IMU/Rate (deg per s)", Math.toDegrees(_onboardImu.getGyroRateZ()));
    DogLog.log("Swerve/Onboard IMU/Turned Since Boot (deg)", onboardTurned);
    DogLog.log("Swerve/Onboard IMU/Pigeon Turned Since Boot (deg)", pigeonTurned);
    DogLog.log("Swerve/Onboard IMU/Drift vs Pigeon (deg)", onboardTurned - pigeonTurned);
  }

  /** Call every robot loop; v3 has no automatic mechanism periodic. */
  public void periodic() {
    DogLog.time("Timing/Swerve/periodic()");

    updateVisionPoseEstimates();
    logOnboardImu();

    var speeds = getState().Velocity;
    _filteredSpeeds =
        new ChassisVelocities(
            _vxFilter.calculate(speeds.vx),
            _vyFilter.calculate(speeds.vy),
            _omegaFilter.calculate(speeds.omega));

    if (!_hasAppliedDriverPerspective || RobotState.isDisabled()) {
      MatchState.getAlliance()
          .ifPresent(
              allianceColor -> {
                setOperatorForwardDirection(FieldFrame.operatorForward(allianceColor));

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
            double thetaStdDevs =
                visionMayCorrectHeading(
                        e, RobotState.isDisabled(), getState().Velocity, _filteredSpeeds)
                    ? stdDevs[2]
                    : VisionPoseEstimator.IGNORED_STD_DEV;
            addVisionMeasurement(
                e.pose().toPose2d(),
                fpgaToCurrentTime(e.timestamp()),
                VecBuilder.fill(stdDevs[0], stdDevs[1], thetaStdDevs));
          });
    }

    DogLog.log(getName() + "/Current Command", currentCommandName());
    DogLog.log(getName() + "/Has Error", _hasError);

    DogLog.timeEnd("Timing/Swerve/periodic()");
  }

  /** Call every simulation loop. */
  public void simulationPeriodic() {
    _visionSystemSim.update(getPose());
  }

  /** Calculates the chassis MOI given angular chassis kA in volts/rad/s^2 per each module. */
  public Command calculateMOI() {
    final DCMotor driveMotor = MotorConstants.krakenX60;

    // no requirements: it only reads the drivetrain (utility OpModes run it after Enable)
    return Command.noRequirements(
            co -> {
              double chassisTorque = 0;

              for (int module = 0; module < 4; module++) {
                double moduleToCenter = getModuleLocations()[module].getNorm();
                double moduleForce =
                    driveMotor.getTorque(
                            driveMotor.getCurrent(0, _angularkAPerModule.get()[module]))
                        * TunerConstants.FrontLeft.DriveMotorGearRatio
                        / TunerConstants.FrontLeft.WheelRadius;

                chassisTorque += moduleForce * moduleToCenter;
              }

              double MOI = chassisTorque; // since α = 1, I = τ

              FaultLogger.report("Chassis MOI: " + MOI, FaultType.INFO);
            })
        .named("Calculate Chassis MOI");
  }

  /**
   * Calculate the drive motor max speed and torque accounting for pose PID headroom and stator
   * current limit.
   */
  public Command calculateMotorMaxSpeedAndTorque() {
    final DCMotor driveMotor = MotorConstants.krakenX60;

    final CurrentLimitsConfigs currentLimitsConfigs = new CurrentLimitsConfigs();

    // no requirements: it only reads the drive motor configs (utility OpModes run it after Enable)
    return Command.noRequirements(
            co -> {
              double maxSpeed =
                  Units.radiansPerSecondToRotationsPerMinute(
                      driveMotor.freeSpeed * _headroom.get());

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
                    driveMotor.getTorque(currentLimitsConfigs.StatorCurrentLimit) * _headroom.get();
              }

              maxTorque /= 4;

              FaultLogger.report(
                  "Motor Max Speed (rpm): " + maxSpeed + ", Motor Max Torque: " + maxTorque,
                  FaultType.INFO);
            })
        .named("Calculate Motor Max Speed And Torque");
  }

  // returns the distance traveled by each individual drive wheel in radians
  private double[] getWheelDistancesRadians() {
    SwerveModulePosition[] positions = getState().ModulePositions;

    double[] distances = new double[4];

    for (int i = 0; i < getModules().length; i++) {
      // radians = (meters / radius)
      distances[i] = positions[i].distance / TunerConstants.FrontLeft.WheelRadius;
    }

    return distances;
  }

  private class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.ZERO;
    double gyroDelta = 0.0;
    boolean measuring = false;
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

    return run(co -> {
          state.measuring = false;

          // Measurement sequence; no requirements so it can run beside the drive loop below
          co.fork(
              Command.noRequirements(
                      m -> {
                        // Wait for modules to fully orient before starting measurement
                        m.wait(Seconds.of(1.5));

                        // Record starting measurement
                        state.positions = getWheelDistancesRadians();
                        state.lastAngle = getHeading();
                        state.gyroDelta = 0.0;
                        state.measuring = true;

                        // Update gyro delta
                        while (true) {
                          var rotation = getHeading();
                          state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                          state.lastAngle = rotation;

                          m.yield();
                        }
                      })
                  // When cancelled, calculate and print results (not if cancelled while waiting)
                  .whenExited(
                      () -> {
                        if (!state.measuring) return;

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
                      })
                  .named("Wheel Radius Measurement"));

          // Reset acceleration limiter
          limiter.reset(0.0);

          // Turn in place, accelerating up to full speed
          while (true) {
            double speed = limiter.calculate(angularVelocity.in(RadiansPerSecond));
            setControl(_fieldSpeedsRequest.withVelocity(new ChassisVelocities(0, 0, speed)));

            co.yield();
          }
        })
        .named("Wheel Radius Characterization");
  }

  private Command selfCheckModule(String name, SwerveModule<TalonFX, TalonFX, CANcoder> module) {
    return run(co -> {}).named(name + " Self Check");
  }

  @Override
  public Command selfCheck() {
    return run(co -> {
          // the one-tick shift the old shiftSequence added before its commands
          co.yield();

          // check all modules individually
          co.await(selfCheckModule("Front Left", getModule(0)));
          co.await(selfCheckModule("Front Right", getModule(1)));
          co.await(selfCheckModule("Back Left", getModule(2)));
          co.await(selfCheckModule("Back Right", getModule(3)));
        })
        .named(getName() + " Module Checks");
  }

  @Override
  public void close() {
    super.close();

    _cameras.forEach(c -> c.close());

    _simNotifier.close();

    _faultsTable.close();
  }

  /**
   * CTRE's SysIdSwerveTranslation with TorqueCurrentFOC drive output instead of volts: drive motors
   * get the requested amps, steer holds 0 degrees.
   */
  private static class SysIdSwerveTranslationTorqueCurrent implements SwerveRequest {
    private final TorqueCurrentFOC _driveRequest = new TorqueCurrentFOC(0);
    private final PositionVoltage _steerRequest = new PositionVoltage(0);
    private double _amps = 0;

    public SysIdSwerveTranslationTorqueCurrent withAmps(double amps) {
      _amps = amps;
      return this;
    }

    @Override
    public StatusCode apply(
        SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modulesToApply) {
      for (var module : modulesToApply) {
        module.apply(_driveRequest.withOutput(_amps), _steerRequest.withPosition(0));
      }
      return StatusCode.OK;
    }
  }
}
