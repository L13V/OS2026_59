package frc.robot.subsystems.vision;

import static frc.robot.Constants.VisionConstants.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.wpilibj.RobotController;
import java.util.ArrayList;
import java.util.TreeSet;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Limelight 4 MegaTag2 IO using the documented NetworkTables API. */
public class VisionIOLimelight implements VisionIO, AutoCloseable {
  private final NetworkTableInstance instance;
  private final Supplier<Rotation2d> rotationSupplier;
  private final DoubleSupplier yawVelocitySupplier;
  private final BooleanSupplier gyroConnectedSupplier;
  private final DoubleArrayPublisher orientationPublisher;
  private final IntegerPublisher imuModePublisher;
  private final DoubleSubscriber heartbeatSubscriber;
  private final DoubleArraySubscriber poseSubscriber;

  public VisionIOLimelight(
      String name,
      Supplier<Rotation2d> rotationSupplier,
      DoubleSupplier yawVelocitySupplier,
      BooleanSupplier gyroConnectedSupplier) {
    this.instance = NetworkTableInstance.getDefault();
    this.rotationSupplier = rotationSupplier;
    this.yawVelocitySupplier = yawVelocitySupplier;
    this.gyroConnectedSupplier = gyroConnectedSupplier;
    var table = instance.getTable(name);
    orientationPublisher = table.getDoubleArrayTopic("robot_orientation_set").publish();
    imuModePublisher = table.getIntegerTopic("imumode_set").publish();
    heartbeatSubscriber =
        table.getDoubleTopic("hb").subscribe(0.0, PubSubOption.keepDuplicates(true));
    poseSubscriber =
        table
            .getDoubleArrayTopic("botpose_orb_wpiblue")
            .subscribe(
                new double[0],
                PubSubOption.keepDuplicates(true),
                PubSubOption.pollStorage(20),
                PubSubOption.periodic(0.02));
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    double now = RobotController.getFPGATime() * 1.0e-6;
    double heartbeatTimestamp = heartbeatSubscriber.getLastChange() * 1.0e-6;
    inputs.connected =
        heartbeatTimestamp > 0.0
            && now >= heartbeatTimestamp
            && now - heartbeatTimestamp < connectionTimeoutSeconds;
    inputs.gyroConnected = gyroConnectedSupplier.getAsBoolean();
    inputs.yawVelocityRadPerSec = yawVelocitySupplier.getAsDouble();

    // The estimated heading includes the field offset established by Drive.setPose().
    // Do not alliance-flip it; MegaTag2 always receives blue-origin field heading.
    double yawDegrees = rotationSupplier.get().getDegrees();
    if (inputs.gyroConnected
        && Double.isFinite(yawDegrees)
        && Double.isFinite(inputs.yawVelocityRadPerSec)) {
      orientationPublisher.accept(
          new double[] {
            yawDegrees, Units.radiansToDegrees(inputs.yawVelocityRadPerSec), 0.0, 0.0, 0.0, 0.0
          });
    }
    imuModePublisher.accept(imuMode);
    instance.flush();

    var observations = new ArrayList<PoseObservation>();
    var tagIds = new TreeSet<Integer>();
    inputs.malformedSamples = 0;
    for (var sample : poseSubscriber.readQueue()) {
      var observation = parseObservation(sample.timestamp, sample.value);
      if (observation == null) {
        inputs.malformedSamples++;
        continue;
      }
      observations.add(observation);
      // Optional seven-value raw fiducial blocks are appended to this same pose packet.
      for (int i = 11; i + 6 < sample.value.length; i += 7) {
        double id = sample.value[i];
        if (Double.isFinite(id) && id > 0.0 && id == Math.rint(id)) {
          tagIds.add((int) id);
        }
      }
    }
    inputs.poseObservations = observations.toArray(PoseObservation[]::new);
    inputs.tagIds = tagIds.stream().mapToInt(Integer::intValue).toArray();
  }

  /**
   * Returns null for incomplete or invalid packets; NT timestamps are local server microseconds.
   */
  static PoseObservation parseObservation(long publishTimestampMicros, double[] values) {
    if (values.length < 11 || publishTimestampMicros <= 0) {
      return null;
    }
    for (int i = 0; i < 11; i++) {
      if (!Double.isFinite(values[i])) {
        return null;
      }
    }
    if (values[6] < 0.0
        || values[7] < 0.0
        || values[7] > Integer.MAX_VALUE
        || values[7] != Math.rint(values[7])
        || values[9] < 0.0) {
      return null;
    }
    return new PoseObservation(
        publishTimestampMicros * 1.0e-6 - values[6] * 1.0e-3,
        new Pose3d(
            values[0],
            values[1],
            values[2],
            new Rotation3d(
                Units.degreesToRadians(values[3]),
                Units.degreesToRadians(values[4]),
                Units.degreesToRadians(values[5]))),
        (int) values[7],
        values[9]);
  }

  @Override
  public void close() {
    orientationPublisher.close();
    imuModePublisher.close();
    heartbeatSubscriber.close();
    poseSubscriber.close();
  }
}
