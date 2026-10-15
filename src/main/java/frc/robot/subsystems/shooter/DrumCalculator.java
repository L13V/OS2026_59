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
  private static final DrumCalculator instance = new DrumCalculator();

  public static DrumCalculator getInstance() {
    return instance;
  }

  /**
   * Represents the calculated parameters for a shot.
   *
   * @param isValid Whether the distance is inside the tuned range of the speed table.
   * @param distanceMeters Distance from the drum to the target center.
   * @param targetHeading Field-relative heading the robot should turn to (back facing target).
   * @param headingError Target heading minus current heading, wrapped to [-180, 180] degrees.
   * @param drumVelocityRps Target drum velocity in rotations per second.
   * @param hoodUp Whether the hood is safe to raise (false inside trench zones).
   * @param shootingAllowed Valid shot, hood up, and heading within tolerance.
   */
  public record ShotParameters(
      boolean isValid,
      double distanceMeters,
      Rotation2d targetHeading,
      Rotation2d headingError,
      double drumVelocityRps,
      boolean hoodUp,
      boolean shootingAllowed) {}

  /*
   * Constants
   */
  /** Distance from robot center to the drum exit, toward the back of the robot. TODO: measure. */
  private static final double drumOffsetMeters = 0.0;

  /** How close the heading must be before shooting is allowed. */
  private static final double headingToleranceDegrees = 3.0;

  /** Speed used when outside the table range or hood is down. */
  private static final double idleRps = 0.0;

  /**
   * Distance (m) -> drum speed (RPS). TODO: replace placeholders with measured values from the
   * robot. Add a row for each distance you test.
   */
  private static final InterpolatingDoubleTreeMap drumRpsTable = new InterpolatingDoubleTreeMap();

  static {
    drumRpsTable.put(1.5, 40.0);
    drumRpsTable.put(2.5, 50.0);
    drumRpsTable.put(3.5, 60.0);
    drumRpsTable.put(4.5, 70.0);
    drumRpsTable.put(5.5, 80.0);
  }

  private static final double minDistance = 1.5;
  private static final double maxDistance = 5.5;

  private final Zones zoneUtil = new Zones();

  private volatile ShotParameters latest =
      new ShotParameters(false, 0.0, new Rotation2d(), new Rotation2d(), idleRps, false, false);

  /** Computes shot parameters for the given field pose. Pure function of the pose and alliance. */
  public ShotParameters calculate(Pose2d robotPose) {
    Translation2d target = AllianceFlipUtil.apply(FieldConstants.hubCenter);
    Translation2d toTarget = target.minus(robotPose.getTranslation());

    // Back of the robot faces the target, so the robot heading is the target direction + 180.
    Rotation2d targetHeading = toTarget.getAngle().plus(Rotation2d.kPi);
    Rotation2d headingError = targetHeading.minus(robotPose.getRotation());

    // When aimed, the drum sits drumOffsetMeters closer to the target than robot center.
    double distance = Math.max(toTarget.getNorm() - drumOffsetMeters, 0.0);

    // Zones are defined in blue-origin coordinates.
    Zone zone = zoneUtil.getZoneFromPose(AllianceFlipUtil.apply(robotPose));
    boolean hoodUp = zone == null || zone.type() != zoneType.hoodUnsafe;

    boolean isValid = distance >= minDistance && distance <= maxDistance;
    double drumVelocityRps = isValid && hoodUp ? drumRpsTable.get(distance) : idleRps;

    boolean headingReady = Math.abs(headingError.getDegrees()) <= headingToleranceDegrees;
    boolean shootingAllowed = isValid && hoodUp && headingReady;

    return new ShotParameters(
        isValid, distance, targetHeading, headingError, drumVelocityRps, hoodUp, shootingAllowed);
  }

  /** Recalculates from the current RobotState pose. Call once per loop. */
  public void update() {
    update(RobotState.getInstance().getRobotPose());
  }

  /** Uses the drivetrain's blue-origin field pose, including any accepted vision corrections. */
  public void update(Pose2d robotPose) {
    latest = calculate(robotPose);
  }

  public ShotParameters getLatest() {
    return latest;
  }

  public void publishShotParameters() {
    var params = getLatest();
    Logger.recordOutput("DrumCalculator/IsValid", params.isValid());
    Logger.recordOutput("DrumCalculator/DistanceMeters", params.distanceMeters());
    Logger.recordOutput("DrumCalculator/TargetHeading", params.targetHeading());
    Logger.recordOutput("DrumCalculator/HeadingErrorDeg", params.headingError().getDegrees());
    Logger.recordOutput("DrumCalculator/DrumVelocityRps", params.drumVelocityRps());
    Logger.recordOutput("DrumCalculator/HoodUp", params.hoodUp());
    Logger.recordOutput("DrumCalculator/ShootingAllowed", params.shootingAllowed());
  }
}
