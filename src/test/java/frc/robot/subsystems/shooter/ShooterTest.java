package frc.robot.subsystems.shooter;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.FieldConstants;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.MotorIO;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ShooterTest {
  private Shooter shooter;

  @BeforeAll
  static void initializeHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void setBlueAlliance() {
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cleanup() {
    if (shooter != null) CommandScheduler.getInstance().unregisterSubsystem(shooter);
    DriverStationSim.resetData();
    DriverStationSim.notifyNewData();
  }

  @Test
  void readsTheLivePoseEachLoopAndUpdatesDistanceAndHeading() {
    var pose = new AtomicReference<>(poseBeforeBlueHub(2.0, Rotation2d.kPi));
    shooter =
        new Shooter(
            new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, pose::get);

    shooter.periodic();
    var first = shooter.getShotParameters();
    assertEquals(2.0, first.distanceMeters(), 1e-9);
    assertEquals(0.0, first.headingError().getRadians(), 1e-9);

    pose.set(poseBeforeBlueHub(3.0, Rotation2d.kZero));
    shooter.periodic();
    var next = shooter.getShotParameters();
    assertEquals(3.0, next.distanceMeters(), 1e-9);
    assertTrue(next.drumVelocityRps() > first.drumVelocityRps());
    assertEquals(Math.PI, Math.abs(next.headingError().getRadians()), 1e-9);
    assertFalse(next.shootingAllowed());
  }

  @Test
  void redAllianceUsesTheSameBlueOriginFieldPoseWithoutDoubleFlipping() {
    DriverStationSim.setAllianceStationId(AllianceStationID.Red1);
    DriverStationSim.notifyNewData();
    Pose2d redPose = AllianceFlipUtil.apply(poseBeforeBlueHub(2.0, Rotation2d.kPi));
    shooter =
        new Shooter(
            new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, () -> redPose);

    shooter.periodic();
    var parameters = shooter.getShotParameters();
    assertEquals(2.0, parameters.distanceMeters(), 1e-9);
    assertEquals(0.0, parameters.headingError().getRadians(), 1e-9);
    assertTrue(parameters.isValid());
  }

  private static Pose2d poseBeforeBlueHub(double distance, Rotation2d heading) {
    return new Pose2d(
        FieldConstants.hubCenter.getX() - distance, FieldConstants.hubCenter.getY(), heading);
  }
}
