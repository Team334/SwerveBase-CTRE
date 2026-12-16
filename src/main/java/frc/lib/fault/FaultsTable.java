// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.lib.fault;

import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import org.wpilib.util.Alert;

/** A group of WPILib Alerts that mirrors a set of faults. */
public class FaultsTable implements AutoCloseable {
  private final String group;
  private final Map<Fault, Alert> alerts = new HashMap<>();

  /** An individual fault, containing necessary information. */
  public static record Fault(String description, FaultType type) {
    @Override
    public final boolean equals(Object other) {
      if (other == this) return true;

      if (other instanceof Fault o) {
        return o.description.equals(description) && o.type.equals(type);
      }

      return false;
    }

    @Override
    public final String toString() {
      return "Fault - " + description + ", Type - " + type.toString();
    }
  }

  /**
   * The type of fault, used for detecting whether the fallible is in a failure state and displaying
   * as alerts.
   */
  public static enum FaultType {
    INFO,
    WARNING,
    ERROR
  }

  public FaultsTable(String group) {
    this.group = group;
  }

  /** Activates the alert of every fault in the set and deactivates all other known alerts. */
  public void set(Set<Fault> faults) {
    for (Fault f : faults) {
      alerts.computeIfAbsent(
          f,
          k ->
              new Alert(
                  group,
                  k.toString(),
                  k.description(),
                  switch (k.type()) {
                    case ERROR -> Alert.Level.HIGH;
                    case WARNING -> Alert.Level.MEDIUM;
                    case INFO -> Alert.Level.LOW;
                  }));
    }
    alerts.forEach((f, a) -> a.set(faults.contains(f)));
  }

  /** Destroys every alert. The table stays usable and recreates alerts as faults come back. */
  @Override
  public void close() {
    alerts.values().forEach(Alert::close);
    alerts.clear();
  }
}
