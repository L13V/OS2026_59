package ramtech.os2026.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Constants.FieldConstants;
import ramtech.os2026.Constants.TargetPoses;
import ramtech.os2026.RobotState;
import ramtech.os2026.subsystems.drive.DriveConstants;
import ramtech.os2026.util.AllianceFlipUtil;
import ramtech.os2026.util.DataProcessing;
import ramtech.os2026.util.HubShiftUtil;
import ramtech.os2026.util.Zones;
import ramtech.os2026.util.Zones.Zone;
import ramtech.os2026.util.Zones.zoneType;

public class ShotCalculator {
    private static ShotCalculator instance = new ShotCalculator();

    public static ShotCalculator getInstance() {
        return instance;
    }

    /**
     * Represents the calculated parameters for a shot.
     *
     * @param hoodAngle        The angle of the hood in degrees from vertical (e.g. 11 to 52).
     * @param flyWheelVelocity The target velocity of the flywheel in rotations per second (RPS).
     * @param robotTargetAngle The target angle of the turret in degrees (Robot forward is 0 degrees).
     * @param shootingReady    Is the robot allowed to index to shoot?
     */
    public record ShotParameters(double hoodAngle, double flyWheelVelocity, double robotTargetAngle,
            boolean shootingReady) {}

    private volatile ShotParameters latest = new ShotParameters(0, 0, 0, false);
    private volatile ShotParameters last = new ShotParameters(0, 0, 0, false);

    private boolean shotRequested = false;

    private static final Zones zoneUtil = new Zones();

    private Pose3d targetPose = TargetPoses.hub;
    private Zone zone = new Zone(0, 0, 0, 0, "Initialize", zoneType.nothing);

    /*
     * Constants
     */

    private static final double shotCeiling = 2.8; // m
    private static final double rpsMin = 50;
    private static final double rpsMax = 85;
    private static final double rpsBump = -1.0;
    private static final double rpsMult = 2.0;

    public static final double hoodMinAngle = Math.toRadians(78);
    private static final double hoodRange = Math.toRadians(41);
    //public static final double hoodMaxAngle = hoodMinAngle - hoodRange; //Practice Field Setting
    private static final double hoodMaxAngle = Math.toRadians(48);//Real Field Setting
    private static final double hoodSafeRange = Math.toRadians(19);
    private static final double hoodSafeAngle = hoodMinAngle - hoodSafeRange;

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
    private static final double maxGyroVelocity = 12;
    private static double tFlight = 0;

    private static final Rotation2d drumAngle = Rotation2d.kPi;

    //Start of the calculations

    public void requestShot(boolean request) {
        shotRequested = request;
    }

    public Rotation2d getAngleToTarget(Pose3d robotPose, Pose3d targetPose) {
        var translationToTarget = targetPose.getTranslation().minus(robotPose.getTranslation());
        Rotation2d fieldAngleToTarget = new Rotation2d(translationToTarget.getX(), translationToTarget.getY());
        Rotation2d robotAngle = fieldAngleToTarget.minus(RobotState.getInstance().getRobotPose().getRotation());
        return robotAngle;
    }

    public double getDrumDistanceToTarget(Pose3d robotPose, Pose3d targetPose) {
        var translationToTarget = targetPose.getTranslation().minus(robotPose.getTranslation());
        return translationToTarget.getNorm();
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
        } //needs review
    }

    public double getDistancetoClosestXThreshhold(Pose3d robotPose) {
        double robotX = robotPose.getX();
        return Math.abs(robotX - getClosestXThreshold(robotX));
    }

    public void update() {

        double tReact = 0.08;

        RobotState robotState = RobotState.getInstance();
        ChassisSpeeds fieldSpeeds = robotState.getChassisSpeeds();
        double gyroAngleRateRaw = robotState.getGyroAngleRate();
        Pose2d robotPose = robotState.getRobotPose();

        // Zones are flat rectangles, so they take the 2D footprint of the 3D pose.
        Zone newZone = zoneUtil.getZoneFromPose(AllianceFlipUtil.apply(robotPose));

        double angleRateLast = 0.0;
        double angleRate = DataProcessing.sanitize(angleRateLast, -maxGyroVelocity, maxGyroVelocity, gyroAngleRateRaw);
        angleRateLast = angleRate;

        // Only x/y translation is compensated. The robot's rotation is held on target by
        // the drive command, so there is no rotation-rate / swing compensation.
        Translation2d fieldVelocity = new Translation2d(fieldSpeeds.vxMetersPerSecond, fieldSpeeds.vyMetersPerSecond);

        if (fieldVelocity.getNorm() > maxChassisVelocity) {
            fieldVelocity = fieldVelocity.times(maxChassisVelocity / fieldVelocity.getNorm());
        }

        Translation2d totalRobotVelocityField = fieldVelocity;

        boolean shotActive = false;

        if (newZone != null) {
            zone = newZone;
        }
        zone = newZone != null ? newZone : zone;

        switch (zone != null ? zone.type() : zoneType.nothing) {
            case passingfarleft:
                shotActive = true;
                targetPose = TargetPoses.leftFarPass;
                break;
            case passingfarright:
                shotActive = true;
                targetPose = TargetPoses.rightFarPass;
                break;
            case passingcloseleft:
                shotActive = true;
                targetPose = TargetPoses.leftClosePass;
                break;
            case passingcloseright:
                shotActive = true;
                targetPose = TargetPoses.rightClosePass;
                break;
            case scoring:
                shotActive = HubShiftUtil.getShiftedShiftInfo().active();
                targetPose = TargetPoses.hub;
                break;
            case nothing:
                shotActive = true;
                targetPose = TargetPoses.hub;
                break;
            default:
                shotActive = true;
                targetPose = TargetPoses.hub;
                break;
        }

        double lastHoodAngleRad = hoodMinAngle - Math.toRadians(last.hoodAngle);

        targetPose = AllianceFlipUtil.apply(targetPose);

        double drumStaticToTarget = getDrumDistanceToTarget(new Pose3d(robotPose), targetPose);

        double vertExit = (Math.sin(lastHoodAngleRad) * ((ballDiameter + flyWheelDiam - ballCompression) / 2));
        double latExit = (Math.cos(lastHoodAngleRad) * ((ballDiameter + flyWheelDiam - ballCompression) / 2));

        double shotHeight = (DriveConstants.wheelRadiusMeters + 0.3874065 + vertExit);
        double trajectoryCeiling = (shotCeiling - shotHeight);
        double vertFinal = (targetPose.getZ() - shotHeight);
        double latStatic = Math.max((drumStaticToTarget + latExit - 0.2714625), 1);

        // --- Target-Relative Frame Transformation ---
        Rotation2d fieldAngleToTarget = new Rotation2d(targetPose.getX() - robotPose.getX(),
                targetPose.getY() - robotPose.getY());

        Translation2d robotVelocityTargetFrame = totalRobotVelocityField.rotateBy(fieldAngleToTarget.unaryMinus());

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

        double velocityTowardsCombo = (latStatic / totalFlightTime) - robotVelocityTowards;

        Translation2d horizontalVelocityCombo = new Translation2d(velocityTowardsCombo, 0 - robotVelocityPerpendicular);

        double hoodAngle = Math.atan2(verticalVelocity, velocityTowardsCombo);

        Translation2d velocityVectorField = horizontalVelocityCombo.rotateBy(fieldAngleToTarget);

        hoodAngle = DataProcessing.rawToSmooth(2, lastHoodAngleRad, hoodAngle);

        if ((robotPose.getY() > 6.944 || robotPose.getY() < 1.1) && ((robotPose.getX() > 4 && robotPose.getX() < 5.2)
                || (((FieldConstants.fieldLength - robotPose.getX()) > 4)
                        && ((FieldConstants.fieldLength - robotPose.getX()) < 5.2)))) {
            hoodAngle = Math.max(hoodAngle, hoodSafeAngle);
        }

        hoodAngle = DataProcessing.sanitize(lastHoodAngleRad, hoodMaxAngle, hoodMinAngle, hoodAngle);

        double velocityInitial = velocityTowardsCombo / Math.cos(hoodAngle);

        double airEst = (airDensity * ballArea * dragCoeff * velocityInitial * 0.5);
        double velocityTarget = velocityInitial
                * (1 + ((airEst * latStatic / (3 * ballMass * velocityInitial * Math.cos(hoodAngle)))));

        if (velocityInitial > velocityTarget) {
            velocityTarget = velocityInitial;
        }

        int sampleMode = 1;

        if (!shotRequested) {
            sampleMode = 100;
            hoodAngle = hoodMinAngle;
        }
        double flyWheelTarget = ((velocityTarget / (flyWheelCircum * flyWheelRatio)) * rpsMult) + rpsBump;
        double flyWheelVelocity = DataProcessing.rawToSmooth(sampleMode, last.flyWheelVelocity, flyWheelTarget);

        flyWheelVelocity = DataProcessing.sanitize(last.flyWheelVelocity, rpsMin, rpsMax, flyWheelVelocity);

        Rotation2d dynamicRobotAngle = velocityVectorField.getAngle().plus(drumAngle);
        double robotTargetAngle = dynamicRobotAngle.getDegrees() - Math.toDegrees((angleRate * tReact));

        latest = new ShotParameters(Units.radiansToDegrees(hoodMinAngle - hoodAngle), flyWheelVelocity,
                robotTargetAngle, ((RobotState.getInstance().getFlywheelRps() > (flyWheelTarget * 0.9))));

        last = latest;
    }

    public void publishShotParameters() { // TODO: Also needs to be periodic.
        var params = getLatest();
        Logger.recordOutput("ShotCalculator/ShotParameters", params);
        // Logger.recordOutput("ShotCalculator/TargetPose", targetPose); // TODO: implement zones for
        // doing targets. check ms2026
        // Logger.recordOutput("swingVelocityX", swingVelocityX);
        // Logger.recordOutput("swingVelocityY", swingVelocityY);
        // Logger.recordOutput("anglerratepose", hoodAngle);
        // Logger.recordOutput("anglerratepose", angleRatePose);
    }

    public ShotParameters getLatest() { // self-expanatory
        return latest;
    }
}
