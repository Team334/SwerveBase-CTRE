package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import frc.robot.commands.Autos;
import frc.robot.utils.FieldFrame;
import org.junit.jupiter.api.Test;

public class AutosTest {
  @Test
  public void redInitialPoseIsFlippedThenConverted() {
    var traj = Choreo.<SwerveSample>loadTrajectory("example").orElseThrow();
    var red = Autos.initialPose(traj, true);
    var expected = FieldFrame.toRobotFrame(traj.getInitialSample(true).orElseThrow().getPose());
    assertEquals(expected, red);
    assertNotEquals(Autos.initialPose(traj, false), red);
  }
}
