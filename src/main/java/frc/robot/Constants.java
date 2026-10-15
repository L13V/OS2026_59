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
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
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
    // Initial speed limit for NEO / MK4n L1+; refine using the measured speed on carpet.
    public static final double maxSpeedMetersPerSec = 4.0;
    public static final double odometryFrequency = 100.0; // Hz
    // Distances between module steering centers: left-right and front-back, respectively.
    public static final double trackWidth = Units.inchesToMeters(23.78);
    public static final double wheelBase = Units.inchesToMeters(22.25);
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

    public static final int frontLeftEncoderCanId = 13;
    public static final int frontRightEncoderCanId = 23;
    public static final int backLeftEncoderCanId = 33;
    public static final int backRightEncoderCanId = 43;

    // Drive motor configuration
    public static final int driveMotorCurrentLimit = 50;
    public static final double wheelRadiusMeters = Units.inchesToMeters(2.0);
    public static final double driveMotorReduction = 7.13; // SDS MK4n L1+
    public static final DCMotor driveGearbox = DCMotor.getNEO(1);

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
    public static final double turnMotorReduction = 18.75; // SDS MK4n steering reduction
    public static final DCMotor turnGearbox = DCMotor.getNEO(1);

    // CANcoder direction; check positive steering is counterclockwise viewed from above.
    public static final boolean turnEncoderInverted = false;
    public static final double turnAbsoluteEncoderTimeoutSeconds = 0.1;
    // Spark steering feedback uses motor encoders, synchronized from the CANcoders while disabled.
    public static final double turnEncoderPositionFactor = 2 * Math.PI / turnMotorReduction;
    public static final double turnEncoderVelocityFactor =
        (2 * Math.PI) / 60.0 / turnMotorReduction;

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

    public static final PositionControlConfig pivotControl = PositionControlConfig.unconfigured();
    // Motor-shaft rotations; establish zero with the bed physically DOWN while disabled.
    public static final double downRotations = 0.0;
    public static final double upRotations = Double.NaN;
    public static final double pivotTimeoutSeconds = 3.0;

    /** Old indexer settings; mapping to the new bed roller still needs confirmation. */
    public static final class PreviousRobot {
      public static final double shootingVolts = 6.0;
      public static final double reverseVolts = -13.0;
      public static final double supplyCurrentLimitAmps = 60.0;
      public static final double statorCurrentLimitAmps = 100.0;

      private PreviousRobot() {}
    }

    private BeltBedConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class FeederConstants {
    public static final int leftRollerCanId = 50;
    public static final int rightRollerCanId = 51;

    /** Old tower settings; its Talon FX current limits are not Spark Max current settings. */
    public static final class PreviousRobot {
      public static final double shootingVolts = 13.0;
      public static final double supplyCurrentLimitAmps = 35.0;
      public static final double statorCurrentLimitAmps = 70.0;

      private PreviousRobot() {}
    }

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

    // Arrival check only. PID, inversion, current limit, and soft limits are flashed on each
    // Spark Max. Position units sent by code are motor-shaft rotations.
    public static final double deployPositionToleranceRotations = 1.0;
    public static final double deployVelocityToleranceRpm = 60.0;
    public static final PositionControlConfig leftDeployControl =
        PositionControlConfig.flashed(deployPositionToleranceRotations, deployVelocityToleranceRpm);
    public static final PositionControlConfig rightDeployControl =
        PositionControlConfig.flashed(deployPositionToleranceRotations, deployVelocityToleranceRpm);
    // Motor-shaft rotations; establish zero with BOTH intake sides physically IN while disabled.
    public static final double leftInRotations = 0.0;
    public static final double rightInRotations = 0.0;
    public static final double leftOutRotations = Double.NaN;
    public static final double rightOutRotations = Double.NaN;
    public static final double bedMoveDelaySeconds = 0.2;
    public static final double deployTimeoutSeconds = 3.0;
    public static final double shootingCloseDurationSeconds = 3.0;

    // Current limits come from the old robot's Kraken intake roller configuration.
    public static final double rollerSupplyCurrentLimitAmps = 30.0;
    public static final double rollerStatorCurrentLimitAmps = 70.0;
    // Voltage calls from the old robot, with the requested enabled idle at 6 V.
    public static final double rollerIdleVolts = 6.0;
    public static final double rollerIntakeVolts = 13.0;
    public static final double rollerShootingVolts = 6.0;
    public static final double rollerReverseVolts = -13.0;
    public static final double rollerRampVoltsPerSecond = 10.0;
    public static final double rollerRampDownVoltsPerSecond = 100_000_000.0;
    public static final double rollerRampMaxStepSeconds = 0.1;
    public static final VoltageControlConfig leftRollerControl =
        new VoltageControlConfig(
            false, rollerSupplyCurrentLimitAmps, rollerStatorCurrentLimitAmps, 13.0);
    public static final VoltageControlConfig rightRollerControl =
        new VoltageControlConfig(
            false, rollerSupplyCurrentLimitAmps, rollerStatorCurrentLimitAmps, 13.0);

    private IntakeConstants() {}
  }

  /** Motor CAN IDs from the RamCAN OS2026 device list. */
  public static final class ShooterConstants {
    public static final int drumLeftACanId = 57;
    public static final int drumLeftBCanId = 58;
    public static final int drumRightACanId = 59;
    public static final int drumRightBCanId = 60;

    /** Old flywheel speed requests and voltage limits; the new drums need separate tuning. */
    public static final class PreviousRobot {
      public static final double peakForwardVolts = 10.0;
      public static final double peakReverseVolts = 4.0;
      public static final double conserveRpm = 30.0 * 60.0;
      public static final double systemCheckRpm = 20.0 * 60.0;
      public static final double minimumShotRpm = 30.0 * 60.0;
      public static final double maximumShotRpm = 80.0 * 60.0;

      private PreviousRobot() {}
    }

    private ShooterConstants() {}
  }

  /** Limelight 4 MegaTag2 setup. Verify mounting pose and the AprilTag pipeline before fusion. */
  public static final class VisionConstants {
    public static final String limelightName = "limelight";
    public static final boolean poseFusionEnabled = false;
    // Use the external Pigeon heading until the Limelight installation has been checked.
    public static final int imuMode = 0;
    public static final double connectionTimeoutSeconds = 0.5;
    public static final double maxMeasurementAgeSeconds = 0.5;
    public static final double maxFutureTimestampSeconds = 0.05;
    public static final double maxAngularVelocityRadPerSec = 2.0 * Math.PI;
    public static final double maxZErrorMeters = 0.75;
    public static final double linearStdDevBaseline = 0.1;
    public static final double minLinearStdDevMeters = 0.1;
    public static final double angularStdDev = Double.POSITIVE_INFINITY;

    private VisionConstants() {}
  }

  /**
   * Arrival window for a Spark Max whose PID, inversion, current limit, and soft limits are
   * flashed. Travel limits are optional; when set, goals outside them are rejected in code.
   */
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

    /** PID stays on the flashed controller. Tolerances are only the code-side arrival check. */
    public static PositionControlConfig flashed(
        double positionToleranceRotations, double velocityToleranceRpm) {
      return new PositionControlConfig(
          0.0,
          0.0,
          0.0,
          false,
          0,
          0.0,
          Double.NaN,
          Double.NaN,
          positionToleranceRotations,
          velocityToleranceRpm);
    }

    public boolean isConfigured() {
      return Double.isFinite(positionToleranceRotations)
          && positionToleranceRotations > 0.0
          && Double.isFinite(velocityToleranceRpm)
          && velocityToleranceRpm > 0.0
          && hasValidTravelLimits();
    }

    public boolean contains(double rotations) {
      if (!isConfigured() || !Double.isFinite(rotations)) return false;
      if (!Double.isFinite(minRotations) && !Double.isFinite(maxRotations)) return true;
      return rotations >= minRotations && rotations <= maxRotations;
    }

    private boolean hasValidTravelLimits() {
      boolean minFinite = Double.isFinite(minRotations);
      boolean maxFinite = Double.isFinite(maxRotations);
      if (!minFinite && !maxFinite) return true;
      return minFinite && maxFinite && minRotations < maxRotations;
    }
  }

  /** Open-loop Talon FX voltage output, with independent motor inversion and current protection. */
  public record VoltageControlConfig(
      boolean inverted,
      double supplyCurrentLimitAmps,
      double statorCurrentLimitAmps,
      double maxRequestedVolts) {
    public boolean isConfigured() {
      return Double.isFinite(supplyCurrentLimitAmps)
          && supplyCurrentLimitAmps > 0.0
          && Double.isFinite(statorCurrentLimitAmps)
          && statorCurrentLimitAmps > 0.0
          && Double.isFinite(maxRequestedVolts)
          && maxRequestedVolts > 0.0;
    }

    public boolean contains(double volts) {
      return isConfigured() && Double.isFinite(volts) && Math.abs(volts) <= maxRequestedVolts;
    }
  }

  /** Talon FX gains use volts and rotations per second; requested roller speeds use RPM. */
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
      return unconfigured(0.0, 0.0);
    }

    /** Retains known motor protection settings while velocity gains and RPM remain unmeasured. */
    public static VelocityControlConfig unconfigured(double supplyAmps, double statorAmps) {
      return new VelocityControlConfig(0, 0, 0, 0, 0, 0, false, supplyAmps, statorAmps, Double.NaN);
    }

    public boolean hasCurrentLimits() {
      return Double.isFinite(supplyCurrentLimitAmps)
          && supplyCurrentLimitAmps > 0.0
          && Double.isFinite(statorCurrentLimitAmps)
          && statorCurrentLimitAmps > 0.0;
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
          && hasCurrentLimits()
          && Double.isFinite(maxRpm)
          && maxRpm > 0.0;
    }

    public boolean contains(double rpm) {
      return isConfigured() && Double.isFinite(rpm) && Math.abs(rpm) <= maxRpm;
    }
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

  /** Shot targets (blue origin), same as the turret robot. */
  public static final class TargetPoses {
    public static Pose3d hub = new Pose3d(4.645, 4.02, 1.82, new Rotation3d());
    public static Pose3d leftFarPass = new Pose3d(1, 4.02 + 1.5, 0.50, new Rotation3d());
    public static Pose3d rightFarPass = new Pose3d(1, 4.02 - 1.5, 0.50, new Rotation3d());
    public static Pose3d leftClosePass = new Pose3d(1, 4.02 + 1.5, 0.50, new Rotation3d());
    public static Pose3d rightClosePass = new Pose3d(1, 4.02 - 1.5, 0.50, new Rotation3d());
  }

  public static final class Offsets {
    /**
     * Robot center -> drum. Replaces the turret robot's turretOffset (-3.25in, -9in, 5in). TODO:
     * measure; drum is on the back, centered.
     */
    public static final Transform3d drumOffset =
        new Transform3d(
            Units.inchesToMeters(-9), Units.inchesToMeters(0), Units.inchesToMeters(5), new Rotation3d());

    public static final Transform2d drumOffset2d =
        new Transform2d(drumOffset.getX(), drumOffset.getY(), new Rotation2d());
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
