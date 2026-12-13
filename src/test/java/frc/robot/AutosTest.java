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
import frc.robot.mechanisms.Swerve;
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

    // example.traj starts at (1.06067, 4.81834, 0 rad); the robot uses Choreo's blue-wall frame
    assertEquals(1.06067, blue.getX(), 1e-4);
    assertEquals(4.81834, blue.getY(), 1e-4);
    assertEquals(0, blue.getRotation().getDegrees(), 1e-6);

    // the 2026 field flips by a half turn about its center; Choreo's field size differs from
    // WPILib's by about a millimeter
    var field = Constants.FieldConstants.field;
    assertEquals(field.getFieldLength(), blue.getX() + red.getX(), 0.01);
    assertEquals(field.getFieldWidth(), blue.getY() + red.getY(), 0.01);
    assertEquals(
        0, red.getRotation().minus(blue.getRotation().plus(Rotation2d.k180deg)).getRadians(), 1e-6);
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
