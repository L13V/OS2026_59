package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.Logger;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class ShotCalculator {
  private static ShotCalculator instance = new ShotCalculator();

  public static ShotCalculator getInstance() {
    return instance;
  }

  /**
   * Represents the calculated parameters for a shot.
   *
   * @param isValid Whether the shot calculation is valid and safe to execute.
   * @param hoodAngle The angle of the hood in degrees from vertical (e.g. 11 to 52).
   * @param flyWheelVelocity The target velocity of the flywheel in rotations per second (RPS).
   * @param flyWheelFeedForward The target feed forward the flywheel in rotations per second (RPS).
   * @param lookAheadAngle The target angle of the turret in degrees (Robot forward is 0 degrees).
   * @param shootingAllowed Is the robot allowed to index to shoot?
   */
  public record ShotParameters(
      boolean isValid,
      double hoodAngle,
      double flyWheelVelocity,
      double flyWheelFeedForward,
      double lookAheadAngle,
      boolean shootingAllowed) {}

  private volatile ShotParameters latest = new ShotParameters(false, 0, 0, 0, 0, false);
  private volatile ShotParameters last = new ShotParameters(false, 0, 0, 0, 0, false);

  public void
      update() { // TODO: All the math goes in here and puts it in latest. make this run in normal
    // periodic instead of the old one. check ms2026
    boolean isValid = true;
    double hoodAngle = 0.0;
    double flyWheelVelocity = 0.0;
    double flyWheelFeedForward = 0.0;
    double lookAheadAngle = 0.0;

    latest =
        new ShotParameters(
            isValid, hoodAngle, flyWheelVelocity, flyWheelFeedForward, lookAheadAngle, true);

    last = latest;
  }

  public void publishShotParameters() { // TODO: Also needs to be periodic.
    var params = getLatest();
    Logger.recordOutput("ShotCalculator/ShotParameters", params);
    // Logger.recordOutput("ShotCalculator/TargetPose", targetPose); // TODO: implement zones for doing targets. check ms2026
    // Logger.recordOutput("swingVelocityX", swingVelocityX);
    // Logger.recordOutput("swingVelocityY", swingVelocityY);
    // Logger.recordOutput("anglerratepose", hoodAngle);
    // Logger.recordOutput("anglerratepose", angleRatePose);
  }

  public ShotParameters getLatest() { // self-expanatory
    return latest;
  }
}
