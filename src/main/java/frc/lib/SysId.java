// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib;

import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;

/** Helpers for running SysId routines. */
public class SysId {
  /** The four SysId tests. Each one runs as its own OpMode (see {@code SysIdOpModes}). */
  public enum Test {
    FORWARD_QUASISTATIC("Forward Quasistatic", true, Direction.FORWARD),
    REVERSE_QUASISTATIC("Reverse Quasistatic", true, Direction.REVERSE),
    FORWARD_DYNAMIC("Forward Dynamic", false, Direction.FORWARD),
    REVERSE_DYNAMIC("Reverse Dynamic", false, Direction.REVERSE);

    private final String _label;
    private final boolean _quasistatic;
    private final Direction _direction;

    Test(String label, boolean quasistatic, Direction direction) {
      _label = label;
      _quasistatic = quasistatic;
      _direction = direction;
    }

    @Override
    public String toString() {
      return _label;
    }
  }

  /**
   * Returns a command that runs one SysId test.
   *
   * @param name The base name of this routine (ex: "Swerve Translation" or "Arm Rotation").
   * @param routine The SysId Routine.
   * @param test Which of the four tests to run.
   */
  public static Command test(String name, SysIdRoutine routine, Test test) {
    return test(name, routine, test, () -> false, () -> false);
  }

  /**
   * Same as {@link #test(String, SysIdRoutine, Test)}, but the test ends early when its stop
   * condition is true. Use this for mechanisms with limited travel (arms, elevators).
   *
   * @param stopForward Ends the forward tests (ex: the mechanism is near its upper limit).
   * @param stopReverse Ends the reverse tests (ex: the mechanism is near its lower limit).
   */
  public static Command test(
      String name,
      SysIdRoutine routine,
      Test test,
      BooleanSupplier stopForward,
      BooleanSupplier stopReverse) {
    var command =
        test._quasistatic ? routine.quasistatic(test._direction) : routine.dynamic(test._direction);

    return command
        .until(test._direction == Direction.FORWARD ? stopForward : stopReverse)
        .named(name + " " + test);
  }
}
