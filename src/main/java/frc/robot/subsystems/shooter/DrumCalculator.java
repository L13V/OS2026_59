package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.Logger;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.Offsets;
import frc.robot.Constants.TargetPoses;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.DataProcessing;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.Zones;
import frc.robot.util.Zones.Zone;
import frc.robot.util.Zones.zoneType;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

import frc.robot.util.RobotState;

/**
 * Drum shot calculator. Instead of aiming a turret, this outputs the field-relative heading the
 * robot must hold so the drum faces the target. The robot heading itself is read from RobotState
 * (drive pose, corrected by the camera), and DriveCommands.joystickDriveAtAngle turns the robot
 * to it. The driver only controls x/y translation (left stick) while shooting.
 */
public class DrumCalculator {
    private static DrumCalculator instance = new DrumCalculator();

    public static DrumCalculator getInstance() {
        return instance;
    }

    /**
     * Represents the calculated parameters for a shot.
     *
     * @param hoodAngle
     *            The angle of the hood in degrees of travel
     * @param flyWheelVelocity
     *            The target velocity of the flywheel in rotations per second (RPS).
     * @param robotHeading
     *            The field-relative heading the robot should hold, in degrees (-180
     *            to 180), with the drum facing the target.
     * @param commandShot
     *            Is the robot being commanded shoot?
     */
    public record ShotParameters(double hoodAngle, double flyWheelVelocity, double flyWheelFeedForward,
            double robotHeading, boolean commandShot) {
    }

    private volatile ShotParameters latest = new ShotParameters(0, 0, 0, 0, false);
    private volatile ShotParameters last = new ShotParameters(0, 0, 0, 0, false);

    private static final Zones zoneUtil = new Zones();
    private boolean shootingAllowed = true;

    /**
     * True while the driver is commanding a shot. While true the hood moves to the
     * calculated angle; while false the hood goes back to hoodMinAngle.
     */
    private volatile boolean command_shoot = false;

    private Pose3d targetPose = TargetPoses.hub;
    private Zone zone = new Zone(0, 0, 0, 0, "Initialize", zoneType.nothing);

    private double headingError = 0.0;

    /*
     * Constants
     */
    private static final double shotCeiling = 2.8; // m
    private static final double rpsMin = 40;
    private static final double rpsMax = 100;
    private static final double rpsBump = 0;
    private static final double rpsMult = 1.2;

    // Angles from horizontal (Radians)
    public static final double hoodMinAngle = Math.toRadians(79);
    public static final double hoodRange = Math.toRadians(37);
    private static final double hoodMaxAngle = hoodMinAngle - hoodRange;

    private static final double g = 9.81; // m/s^2
    private static final double ballMass = 0.227; // kg
    private static final double airDensity = 1.225; // kg/m^3
    private static final double dragCoeff = 0.47; // dimensionless

    private static final double ballDiameter = 0.15; // m
    private static final double ballArea = Math.PI * Math.pow(ballDiameter / 2, 2); // m^2
    private static final double ballCompression = 0.02; // m

    private static final double flyWheelDiam = 0.154; // m
    private static final double flyWheelCircum = flyWheelDiam * Math.PI; // m

    private static final double flyWheelRatio = (22.0 / 44.0); // relative to the motor

    private static final double maxChassisVelocity = 2.0;
    private static double tFlight = 0;

    /** The drum is on the back of the robot, so the back faces the target. */
    private static final Rotation2d drumFacing = Rotation2d.kPi;

    /*
     * Shot command
     */

    public void setCommandShoot(boolean shoot) {
        command_shoot = shoot;
    }

    public boolean getCommandShoot() {
        return command_shoot;
    }

    /*
     * Drum
     */

    public double getDrumDistanceToTarget(Pose3d drumPose, Pose3d targetPose) {
        var translationToTarget = targetPose.getTranslation().minus(drumPose.getTranslation());
        return translationToTarget.getNorm();
    }

    /** @return Field-relative heading the robot should hold, for the drive command. */
    public Rotation2d getTargetHeading() {
        return Rotation2d.fromDegrees(latest.robotHeading);
    }


    public double gettFlight() {
        return tFlight;
    }

    public double getClosestXThreshold(Double xPos) {
        double ourAllianceHoodLower = AllianceFlipUtil.applyX(FieldConstants.ourAllianceHoodLower);
        double opposingAllianceHoodLower = FieldConstants.fieldLength - ourAllianceHoodLower;

        if (AllianceFlipUtil.applyX(xPos) < FieldConstants.fieldLength / 2) {
            return ourAllianceHoodLower;
        } else {
            return opposingAllianceHoodLower;
        }

    }

    public double getDistancetoClosestXThreshhold(Pose3d robotPose) {
        double robotX = robotPose.getX();
        return Math.abs(robotX - getClosestXThreshold(robotX));
    }

    public void update() {

        RobotState robotState = RobotState.getInstance();
        ChassisSpeeds fieldSpeeds = robotState.getFieldSpeeds();
        // Robot heading comes from the drive pose (gyro + camera), not a turret encoder.
        Rotation2d robotHeadingFeedback = robotState.getRotation();

        // Drive/camera pose is 2D (robot on the floor); lift it to 3D, then move to the drum.
        Pose3d robotPose = new Pose3d(robotState.getRobotPose()).transformBy(Offsets.drumOffset);

        // Zones are flat rectangles, so they take the 2D footprint of the 3D pose.
        Zone newZone = zoneUtil.getZoneFromPose(AllianceFlipUtil.apply(robotPose).toPose2d());

        // Only x/y translation is compensated. The robot's rotation is held on target by
        // the drive command, so there is no rotation-rate / swing compensation.
        Translation2d fieldVelocity = new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);

        if (fieldVelocity.getNorm() > maxChassisVelocity) {
            fieldVelocity = fieldVelocity.times(maxChassisVelocity / fieldVelocity.getNorm());
        }

        if (newZone != null) {
            zone = newZone;
        }

        switch (zone != null ? zone.type() : zoneType.nothing) {
            case passingfarleft :
                shootingAllowed = true;
                targetPose = TargetPoses.leftFarPass;
                break;
            case passingfarright :
                shootingAllowed = true;
                targetPose = TargetPoses.rightFarPass;
                break;
            case passingcloseleft :
                shootingAllowed = true;
                targetPose = TargetPoses.leftClosePass;
                break;
            case passingcloseright :
                shootingAllowed = true;
                targetPose = TargetPoses.rightClosePass;
                break;
            case scoring :
                shootingAllowed = HubShiftUtil.getShiftedShiftInfo().active();
                // shootingAllowed = true;
                targetPose = TargetPoses.hub;
                break;
            case hoodUnsafe :
                shootingAllowed = false;
                break;
            case blockShooting :
                shootingAllowed = true;
                break;
            case nothing :
                break;
            default :
                break;
        }

        targetPose = AllianceFlipUtil.apply(targetPose);

        double drumStaticToTarget = getDrumDistanceToTarget(robotPose, targetPose);

        double vertExit = (Math.sin(last.hoodAngle) * ((ballDiameter + flyWheelDiam - ballCompression) / 2));
        double latExit = (Math.cos(last.hoodAngle) * ((ballDiameter + flyWheelDiam - ballCompression) / 2));

        double shotHeight = (DriveConstants.wheelRadiusMeters + 0.3874065 + vertExit);
        double trajectoryCeiling = (shotCeiling - shotHeight);
        double vertFinal = (targetPose.getZ() - shotHeight);
        double latStatic = Math.max((drumStaticToTarget + latExit - 0.2714625), 1);

        // --- Target-Relative Frame Transformation ---
        Rotation2d fieldAngleToTarget = new Rotation2d(targetPose.getX() - robotPose.getX(),
                targetPose.getY() - robotPose.getY());

        // 1. Rotate the robot's absolute velocity into the target's frame of reference.
        // X becomes velocity TOWARDS the target. Y becomes velocity PERPENDICULAR to
        // the target.
        Translation2d robotVelocityTargetFrame = fieldVelocity.rotateBy(fieldAngleToTarget.unaryMinus());

        double robotVelocityTowards = robotVelocityTargetFrame.getX();
        double robotVelocityPerpendicular = robotVelocityTargetFrame.getY();

        // 1. Vertical velocity to reach the exact ceiling
        double verticalVelocity = Math.sqrt(2 * g * trajectoryCeiling);

        // 2. Time to reach the ceiling (apex)
        double timeToApex = verticalVelocity / g;

        // 3. Time to fall from the ceiling down to the target height
        double timeToTarget = Math.sqrt((2 * (trajectoryCeiling - vertFinal)) / g);

        // 4. Total flight time
        double totalFlightTime = Math.max(timeToApex + timeToTarget, 1);
        tFlight = totalFlightTime;

        double velocityTowardsCombo = (latStatic / totalFlightTime) - robotVelocityTowards;

        Translation2d horizontalVelocityCombo = new Translation2d(velocityTowardsCombo, 0 - robotVelocityPerpendicular);

        double hoodAngle = Math.atan2(verticalVelocity, velocityTowardsCombo);

        Translation2d velocityVectorField = horizontalVelocityCombo.rotateBy(fieldAngleToTarget);

        // FIXED: Properly convert last.hoodAngle (vertical degrees) back to horizontal
        // radians before smoothing/sanitizing
        double lastHoodAngleRad = hoodMinAngle - Math.toRadians(last.hoodAngle);
        hoodAngle = DataProcessing.rawToSmooth(8, lastHoodAngleRad, hoodAngle);

        double distanceToThreshold = getDistancetoClosestXThreshhold(robotPose);

        hoodAngle = DataProcessing.sanitize(lastHoodAngleRad, hoodMaxAngle, hoodMinAngle, hoodAngle);

        double velocityInitial = velocityTowardsCombo / Math.cos(hoodAngle);

        double airEst = (airDensity * ballArea * dragCoeff * velocityInitial * 0.5);
        double velocityTarget = velocityInitial
                * (1 + ((airEst * latStatic / (3 * ballMass * velocityInitial * Math.cos(hoodAngle)))));

        if (velocityInitial > velocityTarget) {
            velocityTarget = velocityInitial;
        }

        // No back wheel on this drum: the ball rolls against the stationary hood, so it
        // leaves at about half the drum surface speed.
        int sampleMode = 1;
        
        if (!command_shoot) {
          sampleMode = 100;
        }

        double flyWheelVelocity = DataProcessing.rawToSmooth(sampleMode, last.flyWheelVelocity, ((velocityTarget / (flyWheelCircum * flyWheelRatio)) * rpsMult) + rpsBump);
        

        //if (distanceToThreshold < 0.7) { // TODO: CHECK
         //   flyWheelVelocity = 60;
        //} ;

        flyWheelVelocity = DataProcessing.sanitize(last.flyWheelVelocity, rpsMin, rpsMax, flyWheelVelocity);

        // Turret: velocityVectorField angle minus robot rotation (turret-relative).
        // Robot heading: stays field-relative, turned so the drum faces along the shot.
        Rotation2d robotHeadingTarget = velocityVectorField.getAngle().plus(drumFacing);
        double robotHeading = robotHeadingTarget.getDegrees();

        headingError = robotHeadingTarget.minus(robotHeadingFeedback).getDegrees();

        // Not commanding a shot: hood goes back to hoodMinAngle (retracted).
        if (!command_shoot) {
            hoodAngle = hoodMinAngle;
        }

        latest = new ShotParameters(Math.toDegrees(hoodMinAngle) - Math.toDegrees(hoodAngle),
                // to 37)
                flyWheelVelocity, 0.0, robotHeading, shootingAllowed);

        last = latest;

    }

    public ShotParameters getLatest() {
        return latest;
    }

    public void publishShotParameters() {
        var params = getLatest();
        Logger.recordOutput("DrumCalculator/ShotParameters", params);
        Logger.recordOutput("DrumCalculator/TargetPose", targetPose);
        Logger.recordOutput("DrumCalculator/CommandShoot", command_shoot);
        Logger.recordOutput("DrumCalculator/HeadingErrorDeg", headingError);
        Logger.recordOutput("DrumCalculator/tFlight", tFlight);
    }
}
