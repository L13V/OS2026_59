package frc.robot.subsystems.vision;

import static frc.robot.Constants.VisionConstants.*;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.FieldConstants;
import java.util.ArrayList;
import org.littletonrobotics.junction.Logger;

/** Fuses validated AprilTag positions with the drivetrain's wheel and gyro pose estimator. */
public class Vision extends SubsystemBase {
  private final VisionConsumer consumer;
  private final VisionIO io;
  private final VisionIOInputsAutoLogged inputs = new VisionIOInputsAutoLogged();
  private final Alert disconnectedAlert =
      new Alert("Limelight is disconnected.", AlertType.kWarning);
  private final Alert setupAlert =
      new Alert(
          "Limelight pose fusion is disabled until camera setup is verified.", AlertType.kWarning);
  private double lastProcessedTimestamp = Double.NEGATIVE_INFINITY;

  public Vision(VisionConsumer consumer, VisionIO io) {
    this.consumer = consumer;
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Vision/Limelight", inputs);
    boolean realMode = Constants.currentMode == Constants.Mode.REAL;
    disconnectedAlert.set(realMode && !inputs.connected);
    setupAlert.set(realMode && !poseFusionEnabled);

    var accepted = new ArrayList<Pose3d>();
    var rejected = new ArrayList<Pose3d>();
    var reasons = new ArrayList<String>();
    double now = Logger.getTimestamp() * 1.0e-6;
    for (var observation : inputs.poseObservations) {
      String reason =
          rejectionReason(observation, inputs, now, lastProcessedTimestamp, poseFusionEnabled);
      if (Double.isFinite(observation.timestampSeconds())
          && observation.timestampSeconds() > 0.0
          && observation.timestampSeconds() <= now + maxFutureTimestampSeconds) {
        lastProcessedTimestamp = Math.max(lastProcessedTimestamp, observation.timestampSeconds());
      }
      if (!reason.isEmpty()) {
        rejected.add(observation.pose());
        reasons.add(reason);
        continue;
      }

      double linearStdDev =
          Math.max(
              minLinearStdDevMeters,
              linearStdDevBaseline
                  * Math.pow(observation.averageTagDistanceMeters(), 2.0)
                  / observation.tagCount());
      // MT2 already depends on our gyro heading; only correct field translation.
      consumer.accept(
          observation.pose().toPose2d(),
          observation.timestampSeconds(),
          VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      accepted.add(observation.pose());
    }
    var tagPoses = new ArrayList<Pose3d>();
    for (int id : inputs.tagIds) {
      FieldConstants.aprilTagLayout.getTagPose(id).ifPresent(tagPoses::add);
    }
    Logger.recordOutput("Vision/Limelight/TagPoses", tagPoses.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Limelight/AcceptedPoses", accepted.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Limelight/RejectedPoses", rejected.toArray(Pose3d[]::new));
    Logger.recordOutput("Vision/Limelight/RejectionReasons", reasons.toArray(String[]::new));
    Logger.recordOutput("Vision/Limelight/PoseFusionEnabled", poseFusionEnabled);
  }

  static String rejectionReason(
      VisionIO.PoseObservation observation,
      VisionIO.VisionIOInputs inputs,
      double now,
      double lastTimestamp,
      boolean fusionEnabled) {
    if (!fusionEnabled) return "Camera setup incomplete";
    if (!inputs.connected) return "Camera disconnected";
    if (!inputs.gyroConnected) return "Gyro disconnected";
    if (!Double.isFinite(inputs.yawVelocityRadPerSec)
        || Math.abs(inputs.yawVelocityRadPerSec) > maxAngularVelocityRadPerSec) {
      return "Robot rotating too fast";
    }
    if (!Double.isFinite(observation.timestampSeconds())
        || observation.timestampSeconds() <= 0.0
        || observation.timestampSeconds() > now + maxFutureTimestampSeconds
        || now - observation.timestampSeconds() > maxMeasurementAgeSeconds) {
      return "Invalid or stale timestamp";
    }
    if (observation.timestampSeconds() <= lastTimestamp) return "Repeated or out-of-order frame";
    if (observation.tagCount() <= 0) return "No tags";
    if (!Double.isFinite(observation.averageTagDistanceMeters())
        || observation.averageTagDistanceMeters() <= 0.0) return "Invalid tag distance";
    var pose = observation.pose();
    if (!Double.isFinite(pose.getX())
        || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getZ())
        || !Double.isFinite(pose.getRotation().getZ())) {
      return "Invalid pose";
    }
    if (Math.abs(pose.getZ()) > maxZErrorMeters) return "Invalid robot height";
    if (pose.getX() < 0.0
        || pose.getX() > FieldConstants.fieldLength
        || pose.getY() < 0.0
        || pose.getY() > FieldConstants.fieldWidth) {
      return "Pose outside field";
    }
    return "";
  }

  @FunctionalInterface
  public interface VisionConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> standardDeviations);
  }
}
