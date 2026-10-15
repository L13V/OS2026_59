package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.beltbed.BeltBed;
import frc.robot.subsystems.intake.Intake;
import frc.robot.util.MotorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class IntakeBedCommandTest {
  private double time;

  @BeforeAll
  static void initializeHal() {
    HAL.initialize(500, 0);
  }

  @AfterEach
  void cleanup() {
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  @Test
  void waitsForBothIntakeSidesThenTheDelayBeforeLoweringBed() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    assertEquals(Intake.Position.OUT, intake.requested);
    time = 0.5;
    command.execute();
    assertNull(bed.requested);
    intake.atTarget = true;
    command.execute();
    time += IntakeConstants.bedMoveDelaySeconds / 2.0;
    command.execute();
    assertNull(bed.requested);
    time += IntakeConstants.bedMoveDelaySeconds;
    command.execute();
    assertEquals(BeltBed.Position.DOWN, bed.requested);
    bed.atTarget = true;
    command.execute();
    assertTrue(command.isFinished());
  }

  @Test
  void failedDeploymentNeverMovesTheBed() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    time = IntakeConstants.deployTimeoutSeconds + 0.1;
    command.execute();
    assertTrue(command.isFinished());
    assertNull(bed.requested);
    assertTrue(intake.stopped);
    assertTrue(bed.stopped);
  }

  @Test
  void lostReferenceDuringDelayStopsTheSequence() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    intake.atTarget = true;
    command.execute();
    intake.ready = false;
    command.execute();
    assertTrue(command.isFinished());
    assertNull(bed.requested);
    assertTrue(intake.stopped);
  }

  @Test
  void retractionRaisesTheBedAndCancellationStopsBoth() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.IN, () -> time);
    command.initialize();
    intake.atTarget = true;
    command.execute();
    time = IntakeConstants.bedMoveDelaySeconds + 0.1;
    command.execute();
    assertEquals(BeltBed.Position.UP, bed.requested);
    command.end(true);
    assertTrue(intake.stopped);
    assertTrue(bed.stopped);
  }

  @Test
  void rejectsUnreadyIntakeBeforeAnyMovement() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    intake.ready = false;
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    assertTrue(command.isFinished());
    assertNull(intake.requested);
    assertNull(bed.requested);
  }

  @Test
  void unconfiguredBedStillMovesBothIntakeSides() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    bed.ready = false;
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    assertEquals(Intake.Position.OUT, intake.requested);
    assertNull(bed.requested);
    intake.atTarget = true;
    command.execute();
    time = IntakeConstants.bedMoveDelaySeconds + 0.1;
    command.execute();
    assertTrue(command.isFinished());
    assertNull(bed.requested);
    assertFalse(intake.stopped);
  }

  @Test
  void intermittentArrivalCannotResetTheOverallDeploymentTimeout() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    intake.atTarget = true;
    command.execute();
    time = 0.1;
    intake.atTarget = false;
    command.execute();
    time = IntakeConstants.deployTimeoutSeconds + 0.1;
    intake.atTarget = true;
    command.execute();
    assertTrue(command.isFinished());
    assertNull(bed.requested);
    assertTrue(intake.stopped);
  }

  @Test
  void bedTimeoutStopsBothPivots() {
    var intake = new FakeIntake();
    var bed = new FakeBed();
    var command = new IntakeBedCommand(intake, bed, Intake.Position.OUT, () -> time);
    command.initialize();
    intake.atTarget = true;
    command.execute();
    time = IntakeConstants.bedMoveDelaySeconds + 0.1;
    command.execute();
    time += frc.robot.Constants.BeltBedConstants.pivotTimeoutSeconds + 0.1;
    command.execute();
    assertTrue(command.isFinished());
    assertTrue(intake.stopped);
    assertTrue(bed.stopped);
  }

  private static class FakeIntake extends Intake {
    boolean ready = true;
    boolean atTarget;
    boolean stopped;
    Position requested;

    FakeIntake() {
      super(new MotorIO() {}, new MotorIO() {}, new MotorIO() {}, new MotorIO() {});
    }

    @Override
    public boolean isDeployReady() {
      return ready;
    }

    @Override
    public boolean canMoveTo(Position position) {
      return ready;
    }

    @Override
    public boolean setPosition(Position position) {
      requested = position;
      stopped = false;
      return ready;
    }

    @Override
    public boolean atPosition() {
      return atTarget;
    }

    @Override
    public void stopDeploy() {
      stopped = true;
    }
  }

  private static class FakeBed extends BeltBed {
    boolean ready = true;
    boolean atTarget;
    boolean stopped;
    Position requested;

    FakeBed() {
      super(new MotorIO() {}, new MotorIO() {});
    }

    @Override
    public boolean isPivotReady() {
      return ready;
    }

    @Override
    public boolean canMoveTo(Position position) {
      return ready;
    }

    @Override
    public boolean setPosition(Position position) {
      requested = position;
      stopped = false;
      return ready;
    }

    @Override
    public boolean atPosition() {
      return atTarget;
    }

    @Override
    public void stopPivot() {
      stopped = true;
    }
  }
}
