// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

/*
 * -----------------------------------
 * Do Ctrl+k & Ctrl+0 to collapse all
 * -----------------------------------
 */
package ramtech.os2026;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.wpilibj.RobotBase;
import java.util.List;
import ramtech.os2026.util.Zones.Zone;
import ramtech.os2026.util.Zones.zoneType;

@SuppressWarnings("unused")
/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running on a roboRIO. Change
 * the value of "simMode" to switch between "sim" (physics sim) and "replay" (log replay from a file).
 */
public final class Constants { // TODO: Make zones applicable for drum

    public static final class FieldConstants {
        public static final AprilTagFieldLayout aprilTagLayout = AprilTagFieldLayout
                .loadField(AprilTagFields.k2026RebuiltWelded);
        public static final double fieldLength = aprilTagLayout.getFieldLength();
        public static final double fieldWidth = aprilTagLayout.getFieldWidth();

        public static final Double ourAllianceHoodLower = 4.645;

        public static final Zone ourLeftTrench = new Zone(4.228694, 6.80339, 4.028694 + 1.1938 - 0.3, 8.069326,
                "Our Left Trench", zoneType.hoodUnsafe);
        public static final Zone ourRightTrench = new Zone(4.228694, 0, 4.028694 + 1.1938 - 0.3, 1.265936,
                "Our Right Trench", zoneType.hoodUnsafe);
        public static final Zone opposingLeftTrench = new Zone(11.318496, 0, 11.318496 + 1.1938, 1.265936,
                "Opposing Left Trench", zoneType.hoodUnsafe);
        public static final Zone opposingRightTrench = new Zone(11.318496, 6.80339, 11.318496 + 1.1938, 8.069326,
                "Opposing Right Trench", zoneType.hoodUnsafe);
        public static final Zone ourAlliance = new Zone(0, 0, 5.222494, 8.069326, "Our Alliance", zoneType.scoring);

        public static final Zone centerPassLeft = new Zone(5.222494, (8.069326 / 2) + 0.1, 11.318496, 8.069326,
                "Left Center", zoneType.passingcloseleft);
        public static final Zone centerPassRight = new Zone(5.222494, 0, 11.318496, (8.069326 / 2) - 0.1,
                "Right Center", zoneType.passingcloseright);

        public static final Zone farPassLeft = new Zone(11.318496, (8.069326 / 2) + 0.1, 16.540988, 8.069326,
                "Opposing Alliance Left", zoneType.passingfarleft);

        public static final Zone farPassRight = new Zone(11.318496, 0, 16.540988, (8.069326 / 2) - 0.1,
                "Opposing Alliance Right", zoneType.passingfarright);

        public static final List<Zone> allZones = List.of(ourLeftTrench, ourRightTrench, opposingLeftTrench,
                opposingRightTrench, ourAlliance, centerPassLeft, centerPassRight, farPassLeft, farPassRight);
    }

    public static final class TargetPoses {
        public static Pose3d hub = new Pose3d(4.645, 4.02, 1.82, new Rotation3d());
        public static Pose3d leftFarPass = new Pose3d(4.0, 4.02 + 3.3, 0.4, new Rotation3d());
        public static Pose3d rightFarPass = new Pose3d(4.0, 4.02 - 3.3, 0.4, new Rotation3d());
        public static Pose3d leftClosePass = new Pose3d(1.5, 4.02 + 2.3, 0.2, new Rotation3d());
        public static Pose3d rightClosePass = new Pose3d(1.5, 4.02 - 2.3, 0.2, new Rotation3d());

    }

    public static final Mode simMode = Mode.SIM;
    public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;
    public static final boolean disableFlipping = false;

    public static enum Mode {
        /** Running on a real robot. */
        REAL,

        /** Running a physics simulator. */
        SIM,

        /** Replaying from a log file. */
        REPLAY
    }

    public static final class BeltBedConstants {
        // Pivot
        public static final int pivotID = 48;
        public static final TalonFXConfiguration pivotConfig = new TalonFXConfiguration();
        public static final double forwardSoftLimit = 24.0;
        public static final double reverseSoftLimit = 0.0;

        static {
            pivotConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
            pivotConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;

            pivotConfig.CurrentLimits.StatorCurrentLimitEnable = false;
            pivotConfig.CurrentLimits.StatorCurrentLimit = 20.0; // TODO: until its too slow.
            pivotConfig.CurrentLimits.SupplyCurrentLimit = 5.0;
            pivotConfig.CurrentLimits.SupplyCurrentLowerLimit = 1.0; // 0.0 = disabled.
            // pivotConfig.CurrentLimits.SupplyCurrentLowerTime = 15.0;

            pivotConfig.Feedback.RotorToSensorRatio = 1.0;
            pivotConfig.Feedback.SensorToMechanismRatio = 1.0;

            pivotConfig.Slot0.kP = 1.0;
            pivotConfig.Slot0.kI = 0.01;
            pivotConfig.Slot0.kD = 0.0;
            pivotConfig.Slot0.kS = 0.0;

            pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
            pivotConfig.SoftwareLimitSwitch.ForwardSoftLimitThreshold = forwardSoftLimit; // TODO: Fix
            pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
            pivotConfig.SoftwareLimitSwitch.ReverseSoftLimitThreshold = reverseSoftLimit; // TODO: Fix
        }
        // Rollers
        public static final int rollerID = 49;
        public static final SparkMaxConfig rollerConfig = new SparkMaxConfig();

        static {
            rollerConfig.idleMode(IdleMode.kCoast);
            rollerConfig.inverted(false);

            rollerConfig.smartCurrentLimit(80, 80);
        }
    }

    public static final class FeederConstants {
        // Rollers
        public static final int feederLeftMotorID = 50;
        public static final int feederRightMotorID = 51;

        public static final SparkMaxConfig feederLeftMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig feederRightMotorConfig = new SparkMaxConfig();

        public static final boolean feederInverted = false; // TODO: Check

        static {
            // Left
            feederLeftMotorConfig.idleMode(IdleMode.kCoast);
            feederLeftMotorConfig.inverted(feederInverted);
            feederLeftMotorConfig.smartCurrentLimit(60, 60);

            // Right
            feederRightMotorConfig.apply(feederLeftMotorConfig);
            feederRightMotorConfig.follow(feederLeftMotorID, true);

        }

    }

    public static final class FlywheelConstants {
        // Rollers
        public static final int leftAMotorID = 57;
        public static final int leftBMotorID = 58;

        public static final int rightAMotorID = 59;
        public static final int rightBMotorID = 60;

        public static final SparkMaxConfig leftAMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig leftBMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig rightAMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig rightBMotorConfig = new SparkMaxConfig();

        public static final boolean flywheelInverted = false;

        static {
            // Left A
            leftAMotorConfig.idleMode(IdleMode.kCoast);
            leftAMotorConfig.inverted(flywheelInverted);
            leftAMotorConfig.smartCurrentLimit(30, 30);
            leftAMotorConfig.closedLoop.p(0.0002);
            leftAMotorConfig.closedLoop.i(0.04);
            leftAMotorConfig.closedLoop.d(0.01);
            leftAMotorConfig.closedLoop.feedForward.kV(0.002);
            leftAMotorConfig.closedLoop.iMaxAccum(0.015);
            leftAMotorConfig.closedLoop.minOutput(-1);
            leftAMotorConfig.closedLoop.maxOutput(-0.3);

            // Left B
            leftBMotorConfig.apply(leftAMotorConfig);
            leftBMotorConfig.follow(leftAMotorID, false);
            leftBMotorConfig.smartCurrentLimit(30, 30);

            // Right A
            rightAMotorConfig.apply(leftAMotorConfig);
            rightAMotorConfig.follow(leftAMotorID, true);
            rightAMotorConfig.smartCurrentLimit(30, 30);

            // Right B
            rightBMotorConfig.apply(leftAMotorConfig);
            rightBMotorConfig.follow(leftAMotorID, true);
            rightBMotorConfig.smartCurrentLimit(30, 30);

        }

    }

    public static final class IntakeConstants {
        // Rollers
        public static final int leftRollerMotorID = 46;
        public static final int rightRollerMotorID = 47;

        public static final TalonFXConfiguration rollerMotorConfig = new TalonFXConfiguration();

        static {
            rollerMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

            rollerMotorConfig.CurrentLimits.StatorCurrentLimitEnable = false;
            rollerMotorConfig.CurrentLimits.StatorCurrentLimit = 30.0; // TODO: until its too slow.
            rollerMotorConfig.CurrentLimits.SupplyCurrentLimit = 30.0;
            rollerMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = 3.0; // 0.0 = disabled.
            rollerMotorConfig.CurrentLimits.SupplyCurrentLowerTime = 10.0;
            rollerMotorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

            rollerMotorConfig.Feedback.RotorToSensorRatio = 1.0;
            rollerMotorConfig.Feedback.SensorToMechanismRatio = 1.0;

        }
        // Deploy Motors
        public static final int deployLeftID = 44;
        public static final int deployRightID = 45;

        public static final double forwardSoftLimit = 25.8; // TODO: Tune Me!!!
        public static final double reverseSoftLimit = 0.0;

        public static final SparkMaxConfig deployLeftConfig = new SparkMaxConfig();
        public static final SparkMaxConfig deployRightConfig = new SparkMaxConfig();

        public static final boolean deployInverted = true; // TODO: Check

        public static final double cosMultiplier = 2; // seconds

        static {
            deployLeftConfig.idleMode(IdleMode.kCoast);
            deployLeftConfig.smartCurrentLimit(10, 10);

            deployLeftConfig.encoder.positionConversionFactor(1.0);
            deployLeftConfig.encoder.velocityConversionFactor(1.0);

            deployLeftConfig.softLimit.forwardSoftLimitEnabled(true);
            deployLeftConfig.softLimit.forwardSoftLimit(forwardSoftLimit);

            deployLeftConfig.closedLoop.p(0.1);
            deployLeftConfig.closedLoop.i(0.001);
            deployLeftConfig.closedLoop.d(0.0);
            deployLeftConfig.closedLoop.feedForward.kS(0.0);
            deployLeftConfig.closedLoop.feedForward.kV(0.0);
            deployLeftConfig.closedLoop.feedForward.kA(0.0);
            deployLeftConfig.closedLoop.iMaxAccum(0.01);
            deployLeftConfig.closedLoop.minOutput(-0.5);
            deployLeftConfig.closedLoop.maxOutput(0.5);

            deployLeftConfig.softLimit.forwardSoftLimitEnabled(true);
            deployLeftConfig.softLimit.reverseSoftLimitEnabled(true);
            deployLeftConfig.softLimit.forwardSoftLimit(forwardSoftLimit); // TODO: set limit
            deployLeftConfig.softLimit.reverseSoftLimit(reverseSoftLimit); // TODO: set limit

            deployRightConfig.apply(deployLeftConfig);

            if (!deployInverted) {
                deployLeftConfig.inverted(false);
                deployRightConfig.inverted(true);
            } else {
                deployLeftConfig.inverted(true);
                deployRightConfig.inverted(false);
            }
        }
    }

    public static final class HoodConstants {

        public static final int leftMotorID = 52;
        public static final int rightMotorID = 53;

        public static final double forwardSoftLimit = 40; // TODO: Tune Me!!!
        public static final double reverseSoftLimit = 0.0;

        public static final SparkMaxConfig leftMotorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig rightMotorConfig = new SparkMaxConfig();

        public static final boolean pivotInverted = true; // TODO: Check

        static {
            leftMotorConfig.idleMode(IdleMode.kBrake);

            leftMotorConfig.smartCurrentLimit(10, 10);

            leftMotorConfig.encoder.positionConversionFactor(1.0);
            leftMotorConfig.encoder.velocityConversionFactor(1.0);

            leftMotorConfig.closedLoop.p(0.1);
            leftMotorConfig.closedLoop.i(0.001);
            leftMotorConfig.closedLoop.d(0.0);
            leftMotorConfig.closedLoop.feedForward.kS(0.0);
            leftMotorConfig.closedLoop.feedForward.kV(0.0);
            leftMotorConfig.closedLoop.feedForward.kA(0.0);
            leftMotorConfig.closedLoop.iMaxAccum(0.01);
            leftMotorConfig.closedLoop.minOutput(-0.5);
            leftMotorConfig.closedLoop.maxOutput(0.5);

            leftMotorConfig.softLimit.forwardSoftLimitEnabled(true);
            leftMotorConfig.softLimit.reverseSoftLimitEnabled(true);
            leftMotorConfig.softLimit.forwardSoftLimit(forwardSoftLimit); // TODO: set limit
            leftMotorConfig.softLimit.reverseSoftLimit(reverseSoftLimit); // TODO: set limit

            rightMotorConfig.apply(leftMotorConfig);
            rightMotorConfig.follow(leftMotorID, true);
        }
    }

}
