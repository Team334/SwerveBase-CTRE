// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib;

import static frc.lib.util.UnitTestingUtil.*;
import static org.junit.jupiter.api.Assertions.*;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import frc.lib.fault.FaultsTable.Fault;
import frc.lib.fault.FaultsTable.FaultType;
import frc.lib.subsystem.AdvancedSubsystem;
import frc.lib.util.UnitTestingUtil;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

public class AdvancedSubsystemTest {
  private class TestImpl extends AdvancedSubsystem {
    public TestImpl() {
      super(UnitTestingUtil.getNtInst());
    }

    public double speed() {
      return 0;
    }

    @Override
    public Command selfCheck() {
      return run(co -> {
            // check devices first
            if (true) addFault("FAULT 1", FaultType.WARNING);
            co.yield();

            if (true) addFault("FAULT 2", FaultType.WARNING);
            co.yield();

            if (true) addFault("FAULT 3", FaultType.ERROR);
            co.yield();

            // then check the subsystem
            if (speed() < 2) addFault("TOO SLOW", FaultType.WARNING);
          })
          .named("Test Self Check");
    }

    @Override
    public void close() {}
  }

  private TestImpl _sub;

  @BeforeEach
  public void setup() {
    setupTests();

    _sub = new TestImpl();
  }

  @AfterEach
  public void close() {
    reset(_sub);
  }

  @Test
  public void addFault() {
    _sub.addFault("FAULT 1", FaultType.ERROR);

    assertEquals(1, _sub.getFaults().size());

    assert _sub.hasFault("FAULT 1", FaultType.ERROR);
  }

  @Test
  public void faultEquality() {
    Fault f1 = new Fault("FAULT 1", FaultType.ERROR);
    Fault f2 = new Fault("FAULT 1", FaultType.ERROR);

    assert f1.equals(f2);
  }

  @Test
  public void duplicateFaults() {
    _sub.addFault("FAULT 1", FaultType.ERROR);
    _sub.addFault("FAULT 1", FaultType.ERROR);

    assertEquals(1, _sub.getFaults().size());
  }

  @Test
  public void clearFaults() {
    _sub.addFault("FAULT 1", FaultType.WARNING);
    _sub.addFault("FAULT 2", FaultType.ERROR);

    _sub.clearFaults();

    assertEquals(0, _sub.getFaults().size());
  }

  @Test
  public void hasError() {
    _sub.addFault("FAULT 1", FaultType.ERROR);

    assert _sub.hasError();
  }

  @Test
  public void selfCheckFinish() {
    var cmd = _sub.fullSelfCheck();
    runToCompletion(cmd);

    assertFalse(Scheduler.getDefault().isRunning(cmd));

    // should give FAULT 3 error
    assertEquals(3, _sub.getFaults().size());

    // should contain these faults
    assert _sub.hasFault("FAULT 1", FaultType.WARNING);
    assert _sub.hasFault("FAULT 2", FaultType.WARNING);
    assert _sub.hasFault("FAULT 3", FaultType.ERROR);
  }

  @Test
  public void currentCommandName() {
    assertEquals("None", _sub.currentCommandName()); // doing nothing

    var test = _sub.run(co -> co.park()).named("Test Command");

    run(test, 3);

    assertEquals("Test Command", _sub.currentCommandName());

    Scheduler.getDefault().cancel(test);

    assertEquals("None", _sub.currentCommandName());
  }
}
