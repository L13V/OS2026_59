package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.beltbed.BeltBed;
import frc.robot.util.MotorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class ShootingIntakeCoordinatorTest {
  private boolean shooting;
  private final FakeIntake intake = new FakeIntake();
  private final FakeBed bed = new FakeBed();
  private final ShootingIntakeCoordinator coordinator =
      new ShootingIntakeCoordinator(
          intake,
          bed,
          () -> shooting,
          new ShootingIntakeMotion(
              new ShootingIntakeMotion.Config(0, 10, 0, -20, 0, 8, 4, 0.2, 3)));

  @BeforeAll
  static void initializeHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void enable() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void cleanup() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  @Test
  void shootingStateChangesDriveActualPositionRequestMethods() {
    coordinator.periodic();
    assertEquals(0, intake.requests);
    shooting = true;
    coordinator.periodic();
    assertEquals(1, intake.requests);
    assertEquals(10, intake.leftTarget);
    assertEquals(-20, intake.rightTarget);
    intake.leftPosition = 7;
    intake.rightPosition = -14;
    shooting = false;
    coordinator.periodic();
    assertEquals(10, intake.leftTarget);
    assertEquals(-20, intake.rightTarget);
    assertEquals(2, intake.requests);
  }

  @Test
  void explicitDeploymentKeepsPriorityAndFailedDeploymentBlocksShooting() {
    shooting = true;
    intake.setPositionSequenceActive(true);
    coordinator.periodic();
    assertEquals(0, intake.requests);
    intake.finishPositionSequence(false);
    coordinator.periodic();
    assertEquals(0, intake.requests);
    intake.setPositionSequenceActive(true);
    intake.finishPositionSequence(true);
    coordinator.periodic();
    assertEquals(1, intake.requests);
  }

  @Test
  void lostReferenceStopsAllPivotsWithoutReopeningOnRelease() {
    shooting = true;
    coordinator.periodic();
    intake.ready = false;
    coordinator.periodic();
    assertTrue(intake.stopped);
    assertTrue(bed.stopped);
    int requests = intake.requests;
    intake.ready = true;
    shooting = false;
    coordinator.periodic();
    assertEquals(requests, intake.requests);
    assertTrue(intake.stopped);
  }

  @Test
  void disablingDoesNotRequestAnExtension() {
    shooting = true;
    coordinator.periodic();
    int requests = intake.requests;
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    shooting = false;
    coordinator.periodic();
    assertEquals(requests, intake.requests);
  }

  private static class FakeIntake extends Intake {
    boolean ready = true;
    boolean stopped;
    int requests;
    double leftPosition = 10;
    double rightPosition = -20;
    double leftTarget;
    double rightTarget;

    FakeIntake() {
      super(new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, new MotorIO() {});
    }

    @Override
    public boolean isDeployReady() {
      return ready;
    }

    @Override
    public double getLeftDeployRotations() {
      return leftPosition;
    }

    @Override
    public double getRightDeployRotations() {
      return rightPosition;
    }

    @Override
    public boolean atPosition(Position position) {
      return false;
    }

    @Override
    public boolean setDeployPositions(double left, double right) {
      requests++;
      leftTarget = left;
      rightTarget = right;
      stopped = false;
      return true;
    }

    @Override
    public void stopDeploy() {
      stopped = true;
    }
  }

  private static class FakeBed extends BeltBed {
    boolean stopped;

    FakeBed() {
      super(new MotorIO() {}, new MotorIO() {});
    }

    @Override
    public boolean isPivotReady() {
      return true;
    }

    @Override
    public double getPivotRotations() {
      return 0;
    }

    @Override
    public boolean atPosition(Position position) {
      return false;
    }

    @Override
    public boolean setPivotPositionRotations(double rotations) {
      stopped = false;
      return true;
    }

    @Override
    public void stopPivot() {
      stopped = true;
    }
  }
}
