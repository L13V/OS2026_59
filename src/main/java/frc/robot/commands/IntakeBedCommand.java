package frc.robot.commands;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.BeltBedConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.beltbed.BeltBed;
import frc.robot.subsystems.intake.Intake;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/** Moves both intake sides first, verifies deployment, then moves the belt bed after a delay. */
public class IntakeBedCommand extends Command {
  private enum Stage {
    MOVING_INTAKE,
    SETTLING,
    MOVING_BED,
    COMPLETE,
    FAILED
  }

  private final Intake intake;
  private final BeltBed bed;
  private final Intake.Position intakePosition;
  private final BeltBed.Position bedPosition;
  private final DoubleSupplier clock;
  private final Alert failureAlert;
  private Stage stage = Stage.FAILED;
  private boolean moveBed;
  private double intakeStartTime;
  private double stageStartTime;

  public IntakeBedCommand(Intake intake, BeltBed bed, Intake.Position position) {
    this(intake, bed, position, Timer::getFPGATimestamp);
  }

  IntakeBedCommand(Intake intake, BeltBed bed, Intake.Position position, DoubleSupplier clock) {
    this.intake = intake;
    this.bed = bed;
    this.intakePosition = position;
    this.bedPosition =
        position == Intake.Position.OUT ? BeltBed.Position.DOWN : BeltBed.Position.UP;
    this.clock = clock;
    failureAlert =
        new Alert(
            "Intake/bed " + position + " move failed; see IntakeBed/Failure.", AlertType.kError);
    addRequirements(intake, bed);
  }

  @Override
  public void initialize() {
    intake.setPositionSequenceActive(true);
    intake.stopDeploy();
    bed.stopPivot();
    failureAlert.set(false);
    Logger.recordOutput("IntakeBed/Failure", "");
    Logger.recordOutput("IntakeBed/RequestedPosition", intakePosition);
    if (!intake.canMoveTo(intakePosition)) {
      fail(
          "Configure and reference both intake deploy Spark Maxes and their targets before moving.");
      return;
    }
    if (bed.isPivotConfigured() && !bed.canMoveTo(bedPosition)) {
      fail("Reference the belt-bed pivot before moving it.");
      return;
    }
    // The bed pivot stays out of this move until its own config and encoder reference exist.
    moveBed = bed.canMoveTo(bedPosition);
    Logger.recordOutput("IntakeBed/MovesBed", moveBed);
    if (!intake.setPosition(intakePosition)) {
      fail("Intake rejected its position request.");
      return;
    }
    intakeStartTime = clock.getAsDouble();
    setStage(Stage.MOVING_INTAKE);
  }

  @Override
  public void execute() {
    if (isFinished()) return;
    if (!intake.isDeployReady() || (moveBed && !bed.isPivotReady())) {
      fail("A pivot lost its connection or encoder reference.");
      return;
    }
    double now = clock.getAsDouble();
    if ((stage == Stage.MOVING_INTAKE || stage == Stage.SETTLING)
        && now - intakeStartTime >= IntakeConstants.deployTimeoutSeconds) {
      fail("Both intake sides did not reach and settle at their targets before the timeout.");
      return;
    }
    switch (stage) {
      case MOVING_INTAKE:
        if (intake.atPosition()) {
          setStage(Stage.SETTLING);
        }
        break;
      case SETTLING:
        if (!intake.atPosition()) {
          // Restart the settling delay if either side moves away from its target.
          setStage(Stage.MOVING_INTAKE);
        } else if (now - stageStartTime >= IntakeConstants.bedMoveDelaySeconds) {
          if (!moveBed) {
            setStage(Stage.COMPLETE);
          } else if (bed.setPosition(bedPosition)) {
            setStage(Stage.MOVING_BED);
          } else {
            fail("Belt bed rejected its position request.");
          }
        }
        break;
      case MOVING_BED:
        if (!intake.atPosition()) {
          fail("An intake side moved away from its target while the bed was moving.");
        } else if (bed.atPosition()) {
          setStage(Stage.COMPLETE);
        } else if (now - stageStartTime >= BeltBedConstants.pivotTimeoutSeconds) {
          fail("Belt bed did not reach its target before the timeout.");
        }
        break;
      default:
        break;
    }
  }

  @Override
  public boolean isFinished() {
    return stage == Stage.COMPLETE || stage == Stage.FAILED;
  }

  @Override
  public void end(boolean interrupted) {
    if (interrupted) {
      fail("Move interrupted.");
    }
    intake.finishPositionSequence(!interrupted && stage == Stage.COMPLETE);
    // Successful moves keep their targets to hold position. Disable clears all targets.
  }

  private void setStage(Stage stage) {
    this.stage = stage;
    stageStartTime = clock.getAsDouble();
    Logger.recordOutput("IntakeBed/Stage", stage);
  }

  private void fail(String reason) {
    intake.stopDeploy();
    bed.stopPivot();
    failureAlert.set(true);
    Logger.recordOutput("IntakeBed/Failure", reason);
    setStage(Stage.FAILED);
  }
}
