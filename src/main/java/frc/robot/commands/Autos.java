package frc.robot.commands;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.swerve.SwerveRequest;
import dev.doglog.DogLog;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable.FaultType;
import frc.robot.mechanisms.Swerve;
import frc.robot.utils.FieldFrame;
import java.util.Optional;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.system.Timer;

/** All auton routines. Choreo supplies trajectory data only; a v3 coroutine follows it. */
public class Autos {
  private final Swerve _swerve;
  private final SwerveRequest.Idle _idle = new SwerveRequest.Idle();

  public Autos(Swerve swerve) {
    _swerve = swerve;
  }

  /**
   * Starting pose in the robot (Center/Red) frame. Choreo flips for red in the blue frame, then we
   * convert.
   */
  public static Pose2d initialPose(Trajectory<SwerveSample> traj, boolean isRed) {
    return FieldFrame.toRobotFrame(traj.getInitialSample(isRed).orElseThrow().getPose());
  }

  private static Pose2d[] robotFramePoses(Trajectory<SwerveSample> traj) {
    var bluePoses = traj.getPoses();
    var poses = new Pose2d[bluePoses.length];
    for (int i = 0; i < poses.length; i++) {
      poses[i] = FieldFrame.toRobotFrame(bluePoses[i]);
    }
    return poses;
  }

  public Command followTrajectory(String name, boolean resetOdometry) {
    // loaded here, not on the first auto tick: OpModes build this on DS selection, while disabled
    return followTrajectory(name, Choreo.<SwerveSample>loadTrajectory(name), resetOdometry);
  }

  /** Follows a loaded trajectory. A missing or sample-less one only reports a fault. */
  public Command followTrajectory(
      String name, Optional<Trajectory<SwerveSample>> loaded, boolean resetOdometry) {
    if (loaded.isEmpty() || loaded.get().samples().isEmpty()) {
      return Command.noRequirements(
              co -> FaultLogger.report("Missing or empty trajectory " + name, FaultType.ERROR))
          .named("Follow " + name);
    }

    var traj = loaded.get();
    var bluePath = robotFramePoses(traj);
    var redPath = robotFramePoses(traj.flipped());

    return _swerve
        .run(
            co -> {
              boolean isRed = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;

              DogLog.log("Auto/Current Trajectory", isRed ? redPath : bluePath);
              DogLog.log("Auto/Current Trajectory Name", traj.name());
              DogLog.log("Auto/Current Trajectory Duration", traj.getTotalTime());
              DogLog.log("Auto/Current Trajectory Is Active", true);

              if (resetOdometry) {
                _swerve.resetPose(initialPose(traj, isRed));
              }

              double start = Timer.getTimestamp();
              double elapsed = 0;
              while (elapsed < traj.getTotalTime()) {
                var sample = traj.sampleAt(elapsed, isRed);
                if (sample.isEmpty()) break;
                _swerve.followTrajectory(FieldFrame.toRobotFrame(sample.get()));
                co.yield();
                elapsed = Timer.getTimestamp() - start;
              }
            })
        .whenExited(
            () -> {
              _swerve.setControl(_idle);
              DogLog.log("Auto/Current Trajectory Is Active", false);
            })
        .named("Follow " + name);
  }

  public Command example() {
    return followTrajectory("example", true);
  }

  public Command trenchNeutralBump() {
    return followTrajectory("trenchNeutralBump", true);
  }
}
