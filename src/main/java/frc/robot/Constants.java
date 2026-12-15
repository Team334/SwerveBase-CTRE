// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.CANBus;
import frc.robot.utils.LimelightCamera.LimelightCameraConstants;
import frc.robot.utils.VisionPoseEstimator.VisionPoseEstimatorConstants;
import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.AngularVelocityUnit;
import org.wpilib.units.DistanceUnit;
import org.wpilib.units.LinearVelocityUnit;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Per;
import org.wpilib.units.measure.Time;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  private static final CANBus determineBus(String bus) {
    if (Robot.isSimulation()) {
      return new CANBus("");
    }

    return new CANBus(bus);
  }

  private static final int determineID(int id) {
    if (Robot.isSimulation()) {
      return 20 + id;
    }

    return id;
  }

  public static final Time robotPeriod = Seconds.of(0.02);

  public static final Frequency simNotifierFrequency = Hertz.of(200);

  public static class Ports {
    public static final int driverController = 0;

    // TODO: confirm which SystemCore CAN bus the PDH is wired to
    public static final CANPort pdhBus = CANPort.CAN_S0;
    public static final int pdhId = 1; // REV PDH default CAN ID (CTRE PDP is 0)

    // TODO: confirm the SystemCore Smart I/O channel number and the strip's LED count
    public static final int ledChannel = 0;
    public static final int ledCount = 60;
  }

  public static class MotorConstants {
    public static final DCMotor krakenX60 =
        new DCMotor(12, 7.16, 374.4, 3, Units.rotationsPerMinuteToRadiansPerSecond(6065), 1);

    public static final DCMotor krakenX44 =
        new DCMotor(12, 4.11, 279.1, 3, Units.rotationsPerMinuteToRadiansPerSecond(7758), 1);
  }

  public static class FieldConstants {
    /**
     * Field data with its origin at the field center, +X facing away from the red alliance wall.
     */
    public static final Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

    static {
      centerOrigin(field);
    }

    // uncomment if using the test tag layout
    // public static final Field field;

    // static {
    //   try {
    //     field =
    //         Field.loadFromFile(
    //             org.wpilib.system.Filesystem.getDeployDirectory()
    //                 .toPath()
    //                 .resolve("test-tag-layout.json"));
    //   } catch (Exception e) {
    //     throw new RuntimeException(e);
    //   }
    //   centerOrigin(field);
    // }

    /** Sets the Center/Red origin: field center, rotated 180 degrees from the blue wall frame. */
    private static void centerOrigin(Field f) {
      f.setOrigin(
          new Pose3d(
              f.getFieldLength() / 2, f.getFieldWidth() / 2, 0, new Rotation3d(0, 0, Math.PI)));
    }
  }

  public static class VisionConstants {
    public static final double singleTagStdDevsScaler = 5;

    public static final double translationStdDevsScaler = 1;
    public static final double thetaStdDevsScaler = 1;

    public static final double ambiguityThreshold = 0.2;

    // vision may correct heading only from a 2+ tag solve, and only while disabled or this still
    // (both limits: a yaw-rate limit alone passes full-speed straight driving)
    // TODO: tune on the real robot
    public static final LinearVelocity headingMaxLinearVelocity = MetersPerSecond.of(0.25);
    public static final AngularVelocity headingMaxAngularVelocity = RadiansPerSecond.of(0.25);

    // HDR (team 1156's trick): with a camera's "Vision/<cam>/HDR" tunable on, it alternates these
    // pipelines. Give every camera the same two indices.
    public static final int shadePipeline = 0; // normal exposure
    public static final int sunPipeline = 1; // much lower exposure, for facing the sun
    public static final Time hdrSwitchPeriod = Seconds.of(0.25);

    // Limelights are optional (depends on the game); leave empty when the robot has none. Set each
    // camera's pose in its Limelight web UI.
    public static final List<LimelightCameraConstants> limelights =
        List.of(
            // new LimelightCameraConstants("limelight-front", 1, 4, 6)
            );

    // TODO: tune margins gains if time allows
    public static final double xBoundMargin = 0.01;
    public static final double yBoundMargin = 0.01;
    public static final double zBoundMargin = 0.01;

    // TODO: test cameras at made-up mounting points (front/back, 8 in up, pitched 15 deg up);
    // replace with the real robot's cameras
    public static final String frontCamName = "front-cam";
    public static final String backCamName = "back-cam";

    public static final VisionPoseEstimatorConstants frontCam =
        new VisionPoseEstimatorConstants(
            frontCamName,
            new Transform3d(
                new Translation3d(Units.inchesToMeters(12), 0, Units.inchesToMeters(8)),
                new Rotation3d(0, -Units.degreesToRadians(15), 0)),
            0.2,
            4,
            6);

    public static final VisionPoseEstimatorConstants backCam =
        new VisionPoseEstimatorConstants(
            backCamName,
            new Transform3d(
                new Translation3d(-Units.inchesToMeters(12), 0, Units.inchesToMeters(8)),
                new Rotation3d(0, -Units.degreesToRadians(15), Math.PI)),
            0.2,
            4,
            6);
  }

  public static class SwerveConstants {
    public static final Frequency odometryFrequency = Hertz.of(250);

    public static final Mass mass = Pounds.of(133.7);
    public static final MomentOfInertia moi =
        KilogramSquareMeters.of(0); // TODO: tune moment of inertia via smartdashboard button

    public static final Current frontSlipCurrent =
        Amps.of(120); // TODO: tune front slip current, default is 120A

    // full-stick driver speeds: Comp Drive teleop
    public static final LinearVelocity compTranslationalVelocity = MetersPerSecond.of(4.5);
    public static final AngularVelocity compAngularVelocity = RadiansPerSecond.of(2 * Math.PI);

    // full-stick driver speeds: Testing Drive teleop, safer for the pit and practice
    public static final LinearVelocity testingTranslationalVelocity = MetersPerSecond.of(2.5);
    public static final AngularVelocity testingAngularVelocity = RadiansPerSecond.of(Math.PI);

    public static final LinearVelocity profileTranslationalVelocity = MetersPerSecond.of(1);
    public static final LinearAcceleration profileTranslationalAcceleration =
        MetersPerSecondPerSecond.of(2);

    public static final AngularVelocity profileAngularVelocity = RadiansPerSecond.of(Math.PI);
    public static final AngularAcceleration profileAngularAcceleration =
        RadiansPerSecondPerSecond.of(Math.PI * 2);

    public static final Per<LinearVelocityUnit, DistanceUnit> poseTranslationalkP =
        MetersPerSecond.per(Meter).ofNative(0); // TODO: tune pose translation kP
    public static final Per<LinearVelocityUnit, LinearVelocityUnit> poseTranslationalkD =
        MetersPerSecond.per(MetersPerSecond).ofNative(0.0);

    public static final Per<AngularVelocityUnit, AngleUnit> poseRotationkP =
        RadiansPerSecond.per(Radian).ofNative(0);
    public static final Per<AngularVelocityUnit, AngularVelocityUnit> poseRotationkD =
        RadiansPerSecond.per(RadiansPerSecond).ofNative(0); // TODO: tune pose rotation kD

    public static final boolean ignorePoseTolerance = true;

    public static final Translation2d poseTranslationTolerance = new Translation2d(0.03, 0.03);
    public static final Rotation2d poseRotationTolerance = Rotation2d.fromDegrees(1);

    public static LinearVelocity translationalDeadband = MetersPerSecond.of(0.01);
    public static AngularVelocity rotationalDeadband = RadiansPerSecond.of(0.01);
  }
}
