// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.util.Zones.Zone;
import frc.robot.util.Zones.zoneType;
import java.util.List;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants { // TODO: Make zones applicable for drum

  /** Swerve configuration. */
  public static final class DriveConstants {
    public static final double maxSpeedMetersPerSec = 4.8;
    public static final double odometryFrequency = 100.0; // Hz
    public static final double trackWidth = Units.inchesToMeters(26.5);
    public static final double wheelBase = Units.inchesToMeters(26.5);
    public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);
    public static final Translation2d[] moduleTranslations =
        new Translation2d[] {
          new Translation2d(trackWidth / 2.0, wheelBase / 2.0),
          new Translation2d(trackWidth / 2.0, -wheelBase / 2.0),
          new Translation2d(-trackWidth / 2.0, wheelBase / 2.0),
          new Translation2d(-trackWidth / 2.0, -wheelBase / 2.0)
        };

    // Zeroed rotation values for each module, see setup instructions
    public static final Rotation2d frontLeftZeroRotation = new Rotation2d(0.0);
    public static final Rotation2d frontRightZeroRotation = new Rotation2d(0.0);
    public static final Rotation2d backLeftZeroRotation = new Rotation2d(0.0);
    public static final Rotation2d backRightZeroRotation = new Rotation2d(0.0);

    // Device CAN IDs
    public static final int pigeonCanId = 9;

    public static final int frontLeftDriveCanId = 11;
    public static final int backLeftDriveCanId = 31;
    public static final int frontRightDriveCanId = 21;
    public static final int backRightDriveCanId = 41;

    public static final int frontLeftTurnCanId = 12;
    public static final int backLeftTurnCanId = 32;
    public static final int frontRightTurnCanId = 22;
    public static final int backRightTurnCanId = 42;

    // Drive motor configuration
    public static final int driveMotorCurrentLimit = 50;
    public static final double wheelRadiusMeters = Units.inchesToMeters(1.5);
    public static final double driveMotorReduction =
        (45.0 * 22.0) / (14.0 * 15.0); // MAXSwerve with 14 pinion teeth
    // and 22 spur teeth
    public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);

    // Drive encoder configuration
    public static final double driveEncoderPositionFactor =
        2 * Math.PI / driveMotorReduction; // Rotor Rotations ->
    // Wheel Radians
    public static final double driveEncoderVelocityFactor =
        (2 * Math.PI) / 60.0 / driveMotorReduction; // Rotor RPM ->
    // Wheel Rad/Sec

    // Drive PID configuration
    public static final double driveKp = 0.0;
    public static final double driveKd = 0.0;
    public static final double driveKs = 0.0;
    public static final double driveKv = 0.1;
    public static final double driveSimP = 0.05;
    public static final double driveSimD = 0.0;
    public static final double driveSimKs = 0.0;
    public static final double driveSimKv = 0.0789;

    // Turn motor configuration
    public static final boolean turnInverted = false;
    public static final int turnMotorCurrentLimit = 20;
    public static final double turnMotorReduction = 9424.0 / 203.0;
    public static final DCMotor turnGearbox = DCMotor.getNeo550(1);

    // Turn encoder configuration
    public static final boolean turnEncoderInverted = true;
    public static final double turnEncoderPositionFactor = 2 * Math.PI; // Rotations -> Radians
    public static final double turnEncoderVelocityFactor = (2 * Math.PI) / 60.0; // RPM -> Rad/Sec

    // Turn PID configuration
    public static final double turnKp = 2.0;
    public static final double turnKd = 0.0;
    public static final double turnSimP = 8.0;
    public static final double turnSimD = 0.0;
    public static final double turnPIDMinInput = 0; // Radians
    public static final double turnPIDMaxInput = 2 * Math.PI; // Radians

    // PathPlanner configuration
    public static final double robotMassKg = 74.088;
    public static final double robotMOI = 6.883;
    public static final double wheelCOF = 1.2;
    public static final RobotConfig ppConfig =
        new RobotConfig(
            robotMassKg,
            robotMOI,
            new ModuleConfig(
                wheelRadiusMeters,
                maxSpeedMetersPerSec,
                wheelCOF,
                driveGearbox.withReduction(driveMotorReduction),
                driveMotorCurrentLimit,
                1),
            moduleTranslations);

    private DriveConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class BeltBedConstants {
    public static final int pivotCanId = 48;
    public static final int rollerCanId = 49;

    private BeltBedConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class FeederConstants {
    public static final int leftRollerCanId = 50;
    public static final int rightRollerCanId = 51;

    private FeederConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class HoodConstants {
    public static final int leftPivotCanId = 52;
    public static final int rightPivotCanId = 53;

    private HoodConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class IntakeConstants {
    public static final int leftDeployCanId = 44;
    public static final int rightDeployCanId = 45;
    public static final int leftRollerCanId = 46;
    public static final int rightRollerCanId = 47;

    private IntakeConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class ShooterConstants {
    public static final int drumLeftACanId = 57;
    public static final int drumLeftBCanId = 58;
    public static final int drumRightACanId = 59;
    public static final int drumRightBCanId = 60;

    private ShooterConstants() {}
  }

  public static final class FieldConstants {
    public static final AprilTagFieldLayout aprilTagLayout =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    public static final double fieldLength = aprilTagLayout.getFieldLength();
    public static final double fieldWidth = aprilTagLayout.getFieldWidth();

    public static final Double ourAllianceHoodLower = 4.645;

    public static final Zone ourLeftTrench =
        new Zone(
            4.228694,
            6.80339,
            4.028694 + 1.1938 - 0.3,
            8.069326,
            "Our Left Trench",
            zoneType.hoodUnsafe);
    public static final Zone ourRightTrench =
        new Zone(
            4.228694,
            0,
            4.028694 + 1.1938 - 0.3,
            1.265936,
            "Our Right Trench",
            zoneType.hoodUnsafe);
    public static final Zone opposingLeftTrench =
        new Zone(
            11.318496,
            0,
            11.318496 + 1.1938,
            1.265936,
            "Opposing Left Trench",
            zoneType.hoodUnsafe);
    public static final Zone opposingRightTrench =
        new Zone(
            11.318496,
            6.80339,
            11.318496 + 1.1938,
            8.069326,
            "Opposing Right Trench",
            zoneType.hoodUnsafe);
    public static final Zone ourAlliance =
        new Zone(0, 0, 5.222494, 8.069326, "Our Alliance", zoneType.scoring);

    public static final Zone centerPassLeft =
        new Zone(
            5.222494,
            (8.069326 / 2) + 0.1,
            11.318496,
            8.069326,
            "Left Center",
            zoneType.passingcloseleft);
    public static final Zone centerPassRight =
        new Zone(
            5.222494,
            0,
            11.318496,
            (8.069326 / 2) - 0.1,
            "Right Center",
            zoneType.passingcloseright);

    public static final Zone farPassLeft =
        new Zone(
            11.318496,
            (8.069326 / 2) + 0.1,
            16.540988,
            8.069326,
            "Opposing Alliance Left",
            zoneType.passingfarleft);

    public static final Zone farPassRight =
        new Zone(
            11.318496,
            0,
            16.540988,
            (8.069326 / 2) - 0.1,
            "Opposing Alliance Right",
            zoneType.passingfarright);

    public static final List<Zone> allZones =
        List.of(
            ourLeftTrench,
            ourRightTrench,
            opposingLeftTrench,
            opposingRightTrench,
            ourAlliance,
            centerPassLeft,
            centerPassRight,
            farPassLeft,
            farPassRight);
  }

  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
  public static final boolean disableFlipping = false;

  public static final class IntakeConstants{

    public static final int Left_Intake_D = 44 ; 
    public static final int Right_Intake_D = 45 ; 

    public static final int Left_Intake_R = 46;
    public static final int Right_Intake_R = 47;

  }
  public static final class BedConstants{

    public static final int Belt_Bed_Pivot = 48 ;
    public static final int Belt_Bed_Roller = 49 ;

    public static final int Left_Feeder_Roller = 50 ; 
    public static final int Right_Feeder_Roller = 51 ; 

  }

public static final class Shooter_Constant{

    public static final int Left_Hood_pivot = 52 ; 
    public static final int Right_Hood_pivot = 53 ; 

    public static final int Drum_Left_A = 57 ; 
    public static final int Drum_Left_B = 58 ; 
    public static final int Drum_Right_A = 59 ; 
    public static final int Drum_Right_B= 60 ; 
}

  



  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

}
