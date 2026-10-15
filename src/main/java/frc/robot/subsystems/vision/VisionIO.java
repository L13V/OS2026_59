package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import org.littletonrobotics.junction.AutoLog;

/** Camera inputs are logged before processing so pose fusion can be replayed. */
public interface VisionIO {
  @AutoLog
  class VisionIOInputs {
    public boolean connected = false;
    public boolean gyroConnected = false;
    public double yawVelocityRadPerSec = 0.0;
    public int[] tagIds = new int[0];
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public int malformedSamples = 0;
  }

  /** A latency-corrected MegaTag2 robot pose in the blue-origin field coordinate system. */
  record PoseObservation(
      double timestampSeconds, Pose3d pose, int tagCount, double averageTagDistanceMeters) {}

  default void updateInputs(VisionIOInputs inputs) {}
}
