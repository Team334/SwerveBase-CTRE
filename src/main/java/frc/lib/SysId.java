// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib;

import static org.wpilib.units.Units.Seconds;

import java.util.function.BooleanSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;

/** Helpers for running SysId routines. */
public class SysId {
  /**
   * Returns a command that runs the full SysId routine: quasistatic forward and reverse, then
   * dynamic forward and reverse, with a one second pause between each test.
   *
   * @param name The base name of this routine (ex: "Swerve Translation" or "Arm Rotation").
   * @param routine The SysId Routine.
   */
  public static Command fullRoutine(String name, SysIdRoutine routine) {
    return fullRoutine(name, routine, () -> false, () -> false);
  }

  /**
   * Same as {@link #fullRoutine(String, SysIdRoutine)}, but each test ends early when its stop
   * condition is true. Use this for mechanisms with limited travel (arms, elevators).
   *
   * @param stopForward Ends the forward tests (ex: the mechanism is near its upper limit).
   * @param stopReverse Ends the reverse tests (ex: the mechanism is near its lower limit).
   */
  public static Command fullRoutine(
      String name, SysIdRoutine routine, BooleanSupplier stopForward, BooleanSupplier stopReverse) {
    return Command.noRequirements(
            co -> {
              co.await(routine.quasistatic(Direction.FORWARD).until(stopForward).named("QF"));
              co.wait(Seconds.of(1));
              co.await(routine.quasistatic(Direction.REVERSE).until(stopReverse).named("QR"));
              co.wait(Seconds.of(1));
              co.await(routine.dynamic(Direction.FORWARD).until(stopForward).named("DF"));
              co.wait(Seconds.of(1));
              co.await(routine.dynamic(Direction.REVERSE).until(stopReverse).named("DR"));
            })
        .named(name + " SysId");
  }
}
