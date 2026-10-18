// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package ramtech.os2026.subsystems.drive;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

public class DriveConstants {
    // Initial speed limit for NEO / MK4n L1+; refine using the measured speed on carpet.
    public static final double maxSpeedMetersPerSec = 5.0;
    public static final double odometryFrequency = 100.0; // Hz
    // Distances between module steering centers: left-right and front-back, respectively.
    public static final double trackWidth = Units.inchesToMeters(23.75);
    public static final double wheelBase = Units.inchesToMeters(22.25);
    public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);
    public static final Translation2d[] moduleTranslations = new Translation2d[] {
            new Translation2d(wheelBase / 2.0, trackWidth / 2.0), new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
            new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0) };

    // Zeroed rotation values for each module, see setup instructions
    public static final Rotation2d frontLeftZeroRotation = new Rotation2d(0.7639224529266357);
    public static final Rotation2d frontRightZeroRotation = new Rotation2d(2.070873975753784);
    public static final Rotation2d backLeftZeroRotation = new Rotation2d(2.3669323921203613);
    public static final Rotation2d backRightZeroRotation = new Rotation2d(0.7501165866851807);

    // public static final Rotation2d frontLeftZeroRotation = new Rotation2d(0.7639224529266357 - 3.1263370513916016);
    // public static final Rotation2d frontRightZeroRotation = new Rotation2d(2.070873975753784 + 3.13891863822937);
    // public static final Rotation2d backLeftZeroRotation = new Rotation2d(2.3669323921203613 - 3.135681688785553);
    // public static final Rotation2d backRightZeroRotation = new Rotation2d(0.7501165866851807 + 3.1415162086486816);

    // Device CAN IDs
    public static final int pigeonCanId = 2;

    public static final int frontLeftEncoderCanId = 10;
    public static final int frontRightEncoderCanId = 20;
    public static final int backLeftEncoderCanId = 30;
    public static final int backRightEncoderCanId = 40;

    public static final int frontLeftDriveCanId = 11;
    public static final int frontRightDriveCanId = 21;
    public static final int backLeftDriveCanId = 31;
    public static final int backRightDriveCanId = 41;

    public static final int frontLeftTurnCanId = 12;
    public static final int frontRightTurnCanId = 22;
    public static final int backLeftTurnCanId = 32;
    public static final int backRightTurnCanId = 42;

    // Drive motor configuration
    public static final int driveMotorCurrentLimit = 40;
    public static final double wheelRadiusMeters = Units.inchesToMeters(2.0);
    public static final double driveMotorReduction = 7.13; // MAXSwerve with 14 pinion teeth
    // and 22 spur teeth
    public static final DCMotor driveGearbox = DCMotor.getNEO(1);

    // Drive encoder configuration
    public static final double driveEncoderPositionFactor = 2 * Math.PI / driveMotorReduction; // Rotor Rotations ->
    // Wheel Radians
    public static final double driveEncoderVelocityFactor = (2 * Math.PI) / 60.0 / driveMotorReduction; // Rotor RPM ->
    // Wheel Rad/Sec

    // Drive PID configuration
    public static final double driveKp = 0.0008;
    public static final double driveKd = 0.0;
    public static final double driveKs = 0.0;
    public static final double driveKv = 0.1;
    public static final double driveSimP = 0.05;
    public static final double driveSimD = 0.0;
    public static final double driveSimKs = 0.0;
    public static final double driveSimKv = 0.0789;

    // Turn motor configuration
    public static final boolean turnInverted = true;
    public static final int turnMotorCurrentLimit = 20;
    public static final double turnMotorReduction = 18.75; // SDS MK4n steering reduction
    public static final DCMotor turnGearbox = DCMotor.getNEO(1);

    // Turn encoder configuration
    // Applied to the CANcoder sensor direction (false = counter-clockwise positive)
    public static final boolean turnEncoderInverted = false;
    public static final double turnEncoderPositionFactor = 2 * Math.PI / turnMotorReduction; // Rotations -> Radians
    public static final double turnEncoderVelocityFactor = (2 * Math.PI) / 60.0 / turnMotorReduction; // RPM -> Rad/Sec

    // Turn PID configuration
    public static final double turnKp = 2.0;
    public static final double turnKd = 0.0;
    public static final double turnSimP = 8.0;
    public static final double turnSimD = 0.0;
    public static final double turnPIDMinInput = 0; // Radians
    public static final double turnPIDMaxInput = 2 * Math.PI; // Radians

    // PathPlanner configuration TODO: Update constants for PP.
    public static final double robotMassKg = 74.088;
    public static final double robotMOI = 6.883;
    public static final double wheelCOF = 1.2;
    public static final RobotConfig ppConfig = new RobotConfig(robotMassKg, robotMOI,
            new ModuleConfig(wheelRadiusMeters, maxSpeedMetersPerSec, wheelCOF,
                    driveGearbox.withReduction(driveMotorReduction), driveMotorCurrentLimit, 1),
            moduleTranslations);
}
