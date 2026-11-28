// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib;

import static org.wpilib.units.Units.Seconds;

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
    return Command.noRequirements(
            co -> {
              co.await(routine.quasistatic(Direction.kForward));
              co.wait(Seconds.of(1));
              co.await(routine.quasistatic(Direction.kReverse));
              co.wait(Seconds.of(1));
              co.await(routine.dynamic(Direction.kForward));
              co.wait(Seconds.of(1));
              co.await(routine.dynamic(Direction.kReverse));
            })
        .named(name + " SysId");
  }
}
