package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import frc.robot.Constants.VisionConstants;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.VisionIOInputs;
import org.junit.jupiter.api.Test;

class VisionTest {
  private static VisionIOInputs connectedInputs() {
    var inputs = new VisionIOInputs();
    inputs.connected = true;
    inputs.gyroConnected = true;
    return inputs;
  }

  private static PoseObservation observation(double timestamp, double x, double z, int tags) {
    return new PoseObservation(timestamp, new Pose3d(x, 2.0, z, new Rotation3d()), tags, 2.0);
  }

  @Test
  void acceptsFreshSingleTagMegaTag2Position() {
    assertEquals(
        "",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), connectedInputs(), 10.0, 9.8, true));
  }

  @Test
  void blocksFusionUntilInstallationIsVerified() {
    assertEquals(
        "Camera setup incomplete",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), connectedInputs(), 10.0, 9.8, false));
    assertEquals(Double.POSITIVE_INFINITY, VisionConstants.angularStdDev);
  }

  @Test
  void rejectsDisconnectedCameraOrGyro() {
    var inputs = connectedInputs();
    inputs.connected = false;
    assertEquals(
        "Camera disconnected",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), inputs, 10.0, 9.8, true));
    inputs.connected = true;
    inputs.gyroConnected = false;
    assertEquals(
        "Gyro disconnected",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), inputs, 10.0, 9.8, true));
  }

  @Test
  void rejectsFastSpinsInEitherDirectionAndInvalidRates() {
    for (double rate : new double[] {7.0, -7.0, Double.NaN}) {
      var inputs = connectedInputs();
      inputs.yawVelocityRadPerSec = rate;
      assertEquals(
          "Robot rotating too fast",
          Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), inputs, 10.0, 9.8, true));
    }
  }

  @Test
  void rejectsStaleFutureAndRepeatedMeasurements() {
    for (double timestamp : new double[] {9.0, 11.0, Double.NaN}) {
      assertEquals(
          "Invalid or stale timestamp",
          Vision.rejectionReason(
              observation(timestamp, 2.0, 0.0, 1), connectedInputs(), 10.0, 9.8, true));
    }
    assertEquals(
        "Repeated or out-of-order frame",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 1), connectedInputs(), 10.0, 9.9, true));
  }

  @Test
  void rejectsMissingTagsInvalidHeightAndOutsideField() {
    assertEquals(
        "No tags",
        Vision.rejectionReason(observation(9.9, 2.0, 0.0, 0), connectedInputs(), 10.0, 9.8, true));
    assertEquals(
        "Invalid robot height",
        Vision.rejectionReason(observation(9.9, 2.0, 1.0, 1), connectedInputs(), 10.0, 9.8, true));
    assertEquals(
        "Pose outside field",
        Vision.rejectionReason(observation(9.9, -1.0, 0.0, 1), connectedInputs(), 10.0, 9.8, true));
  }

  @Test
  void rejectsInvalidPoseAndDistance() {
    assertEquals(
        "Invalid pose",
        Vision.rejectionReason(
            observation(9.9, Double.NaN, 0.0, 1), connectedInputs(), 10.0, 9.8, true));
    var sample = new PoseObservation(9.9, new Pose3d(2.0, 2.0, 0.0, new Rotation3d()), 1, 0.0);
    assertEquals(
        "Invalid tag distance", Vision.rejectionReason(sample, connectedInputs(), 10.0, 9.8, true));
  }
}
