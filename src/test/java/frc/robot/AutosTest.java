package frc.robot;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import frc.lib.fault.FaultLogger;
import frc.lib.fault.FaultsTable.Fault;
import frc.lib.fault.FaultsTable.FaultType;
import frc.robot.commands.Autos;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Swerve;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;

public class AutosTest {
  private Swerve _swerve;

  @BeforeEach
  public void setup() {
    setupTests();
    _swerve = TunerConstants.createDrivetrain();
  }

  @AfterEach
  public void close() {
    reset(_swerve);
  }

  @Test
  public void redInitialPoseIsBlueRotatedAboutCenter() {
    var traj = Choreo.<SwerveSample>loadTrajectory("example").orElseThrow();
    var blue = Autos.initialPose(traj, false);
    var red = Autos.initialPose(traj, true);

    // example.traj starts at (1.06067, 4.81834, 0 rad) in the blue-wall frame
    assertEquals(7.21, blue.getX(), 0.05);
    assertEquals(-0.78, blue.getY(), 0.05);
    assertEquals(180, Math.abs(blue.getRotation().getDegrees()), 1);

    // in Center/Red the alliance flip is a half turn about the origin
    assertEquals(-blue.getX(), red.getX(), 1e-6);
    // Choreo flips about its own 8.0692 m field width, the robot frame uses WPILib's 8.069 m
    assertEquals(-blue.getY(), red.getY(), 1e-3);
    assertEquals(
        0,
        red.getRotation().minus(blue.getRotation().plus(Rotation2d.k180deg)).getRadians(),
        1e-6);
  }

  @Test
  public void emptyTrajectoryReportsFaultInsteadOfThrowing() {
    var empty = new Trajectory<SwerveSample>("empty", List.of(), List.of(), List.of());
    var cmd = new Autos(_swerve).followTrajectory("empty", Optional.of(empty), true);

    assertDoesNotThrow(() -> runToCompletion(cmd));

    FaultLogger.update();
    assertTrue(
        FaultLogger.activeFaults()
            .contains(new Fault("Missing or empty trajectory empty", FaultType.ERROR)));
  }
}
