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
          new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)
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

  /** Limelight 4 setup and MegaTag2 measurement filtering. */
  public static final class VisionConstants {
    public static final String limelightName = "limelight";

    // Enable after configuring camera mounting pose, field map, and AprilTag pipeline in the UI.
    public static final boolean poseFusionEnabled = false;

    // Start with the drivetrain gyro. The LL4 internal IMU can be enabled after mounting checks.
    public static final int imuMode = 0;
    public static final double connectionTimeoutSeconds = 0.5;
    public static final double maxMeasurementAgeSeconds = 0.5;
    public static final double maxFutureTimestampSeconds = 0.05;
    public static final double maxAngularVelocityRadPerSec = 2.0 * Math.PI;
    public static final double maxZErrorMeters = 0.75;

    // Starting uncertainty values; tune with logs after installation.
    public static final double linearStdDevBaseline = 0.1;
    public static final double minLinearStdDevMeters = 0.1;
    public static final double angularStdDev = Double.POSITIVE_INFINITY;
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

  public static final class IntakeConstants {

    public static final int Left_Intake_D = 44;
    public static final int Right_Intake_D = 45;

    public static final int Left_Intake_R = 46;
    public static final int Right_Intake_R = 47;

    // Keep existing teammate callers compatible; each CAN ID is defined only above.
    public static final int leftDeployCanId = Left_Intake_D;
    public static final int rightDeployCanId = Right_Intake_D;
    public static final int leftRollerCanId = Left_Intake_R;
    public static final int rightRollerCanId = Right_Intake_R;

    // Kraken roller controllers (Talon FX), separate from the Spark Max deploy motors.
    public static final VelocityControlConfig leftRollerControl =
        VelocityControlConfig.unconfigured();
    public static final VelocityControlConfig rightRollerControl =
        VelocityControlConfig.unconfigured();
    public static final double rollerIdleRpm = Double.NaN;
    public static final double rollerIntakeRpm = Double.NaN;

    // Each unlinked side has its own PID, limits, inversion, and current limit.
    public static final PositionControlConfig leftDeployControl =
        PositionControlConfig.unconfigured();
    public static final PositionControlConfig rightDeployControl =
        PositionControlConfig.unconfigured();

    // Motor-shaft rotations, with zero established manually at the fully IN position.
    public static final double leftInRotations = 0.0;
    public static final double rightInRotations = 0.0;
    public static final double leftOutRotations = Double.NaN;
    public static final double rightOutRotations = Double.NaN;

    public static final double bedMoveDelaySeconds = 0.2;
    public static final double deployTimeoutSeconds = 3.0;

    // Time-based intake sweep while shooting; each side retains its own PID and calibration.
    public static final double shootingCloseDurationSeconds = 3.0;
  }

  public static final class BedConstants {

    public static final int Belt_Bed_Pivot = 48;
    public static final int Belt_Bed_Roller = 49;

    public static final int Left_Feeder_Roller = 50;
    public static final int Right_Feeder_Roller = 51;

    public static final PositionControlConfig pivotControl = PositionControlConfig.unconfigured();
    // Motor-shaft rotations, with zero established manually at the DOWN position.
    public static final double downRotations = 0.0;
    public static final double upRotations = Double.NaN;
    public static final double pivotTimeoutSeconds = 3.0;
  }

  /** Position gains use native motor rotations. An unconfigured axis cannot drive. */
  public record PositionControlConfig(
      double kP,
      double kI,
      double kD,
      boolean inverted,
      int currentLimitAmps,
      double maxOutput,
      double minRotations,
      double maxRotations,
      double positionToleranceRotations,
      double velocityToleranceRpm) {
    public static PositionControlConfig unconfigured() {
      return new PositionControlConfig(
          0.0, 0.0, 0.0, false, 0, 0.0, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }

    public boolean isConfigured() {
      return Double.isFinite(kP)
          && kP > 0.0
          && Double.isFinite(kI)
          && kI >= 0.0
          && Double.isFinite(kD)
          && kD >= 0.0
          && currentLimitAmps > 0
          && Double.isFinite(maxOutput)
          && maxOutput > 0.0
          && maxOutput <= 1.0
          && Double.isFinite(minRotations)
          && Double.isFinite(maxRotations)
          && minRotations < maxRotations
          && Double.isFinite(positionToleranceRotations)
          && positionToleranceRotations > 0.0
          && Double.isFinite(velocityToleranceRpm)
          && velocityToleranceRpm > 0.0;
    }

    public boolean contains(double rotations) {
      return isConfigured()
          && Double.isFinite(rotations)
          && rotations >= minRotations
          && rotations <= maxRotations;
    }
  }

  /**
   * Talon FX velocity gains use volts and motor rotations per second; goals are supplied in RPM.
   */
  public record VelocityControlConfig(
      double kP,
      double kI,
      double kD,
      double kS,
      double kV,
      double kA,
      boolean inverted,
      double supplyCurrentLimitAmps,
      double statorCurrentLimitAmps,
      double maxRpm) {
    public static VelocityControlConfig unconfigured() {
      return new VelocityControlConfig(0, 0, 0, 0, 0, 0, false, 0, 0, Double.NaN);
    }

    public boolean isConfigured() {
      return Double.isFinite(kP)
          && kP > 0.0
          && Double.isFinite(kI)
          && kI >= 0.0
          && Double.isFinite(kD)
          && kD >= 0.0
          && Double.isFinite(kS)
          && kS >= 0.0
          && Double.isFinite(kV)
          && kV >= 0.0
          && Double.isFinite(kA)
          && kA >= 0.0
          && Double.isFinite(supplyCurrentLimitAmps)
          && supplyCurrentLimitAmps > 0.0
          && Double.isFinite(statorCurrentLimitAmps)
          && statorCurrentLimitAmps > 0.0
          && Double.isFinite(maxRpm)
          && maxRpm > 0.0;
    }

    public boolean contains(double rpm) {
      return isConfigured() && Double.isFinite(rpm) && Math.abs(rpm) <= maxRpm;
    }
  }

  public static final class Shooter_Constant {

    public static final int Left_Hood_pivot = 52;
    public static final int Right_Hood_pivot = 53;

    public static final int Drum_Left_A = 57;
    public static final int Drum_Left_B = 58;
    public static final int Drum_Right_A = 59;
    public static final int Drum_Right_B = 60;
  }

  // Compatibility names used by existing subsystem code. Edit IDs in the groups above.
  public static final class BeltBedConstants {
    public static final int pivotCanId = BedConstants.Belt_Bed_Pivot;
    public static final int rollerCanId = BedConstants.Belt_Bed_Roller;
  }

  public static final class FeederConstants {
    public static final int leftRollerCanId = BedConstants.Left_Feeder_Roller;
    public static final int rightRollerCanId = BedConstants.Right_Feeder_Roller;
  }

  public static final class HoodConstants {
    public static final int leftPivotCanId = Shooter_Constant.Left_Hood_pivot;
    public static final int rightPivotCanId = Shooter_Constant.Right_Hood_pivot;
  }

  public static final class ShooterConstants {
    public static final int drumLeftACanId = Shooter_Constant.Drum_Left_A;
    public static final int drumLeftBCanId = Shooter_Constant.Drum_Left_B;
    public static final int drumRightACanId = Shooter_Constant.Drum_Right_A;
    public static final int drumRightBCanId = Shooter_Constant.Drum_Right_B;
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
