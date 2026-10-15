package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.BeltBedConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.beltbed.BeltBed;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/** Updates shooting targets after the scheduler; explicit deployment commands retain priority. */
public final class ShootingIntakeCoordinator {
  private final Intake intake;
  private final BeltBed bed;
  private final BooleanSupplier shootingSupplier;
  private final ShootingIntakeMotion motion;
  private final Alert failedAlert =
      new Alert("Shooting intake move failed; see Intake/Shooting/Failure.", AlertType.kError);

  public ShootingIntakeCoordinator(Intake intake, BeltBed bed, BooleanSupplier shootingSupplier) {
    this(
        intake,
        bed,
        shootingSupplier,
        new ShootingIntakeMotion(
            new ShootingIntakeMotion.Config(
                IntakeConstants.leftInRotations,
                IntakeConstants.leftOutRotations,
                IntakeConstants.rightInRotations,
                IntakeConstants.rightOutRotations,
                BeltBedConstants.downRotations,
                BeltBedConstants.upRotations,
                IntakeConstants.shootingCloseDurationSeconds,
                IntakeConstants.bedMoveDelaySeconds,
                IntakeConstants.deployTimeoutSeconds
                    + BeltBedConstants.pivotTimeoutSeconds
                    + IntakeConstants.bedMoveDelaySeconds)));
  }

  ShootingIntakeCoordinator(
      Intake intake, BeltBed bed, BooleanSupplier shootingSupplier, ShootingIntakeMotion motion) {
    this.intake = intake;
    this.bed = bed;
    this.shootingSupplier = shootingSupplier;
    this.motion = motion;
  }

  public void periodic() {
    boolean shooting = shootingSupplier.getAsBoolean();
    boolean blocked = intake.isPositionSequenceActive() || intake.hasPositionSequenceFailed();
    Logger.recordOutput("Intake/Shooting/Requested", shooting);
    Logger.recordOutput("Intake/Shooting/BlockedByPositionSequence", blocked);
    if (DriverStation.isDisabled() || blocked) {
      motion.cancel();
    } else if (shooting || motion.isActive()) {
      if (!intake.isDeployReady() || !bed.isPivotReady()) {
        motion.abort("An intake or belt-bed pivot lost its connection or encoder reference.");
      } else {
        var targets =
            motion.update(
                shooting,
                Logger.getTimestamp() * 1.0e-6,
                new ShootingIntakeMotion.Feedback(
                    intake.getLeftDeployRotations(),
                    intake.getRightDeployRotations(),
                    bed.getPivotRotations(),
                    intake.atPosition(Intake.Position.IN) && bed.atPosition(BeltBed.Position.UP),
                    intake.atPosition(Intake.Position.OUT) && bed.atPosition(BeltBed.Position.DOWN),
                    intake.atPosition(Intake.Position.IN),
                    intake.atPosition(Intake.Position.OUT)));
        if (targets.isPresent()) {
          var goal = targets.get();
          boolean intakeAccepted =
              intake.setDeployPositions(goal.leftRotations(), goal.rightRotations());
          boolean bedAccepted = bed.setPivotPositionRotations(goal.bedRotations());
          if (!intakeAccepted || !bedAccepted)
            motion.abort("A shooting position target was rejected.");
        }
      }
    }
    boolean fault = motion.getState() == ShootingIntakeMotion.State.FAULT;
    if (fault) {
      intake.stopDeploy();
      bed.stopPivot();
    }
    failedAlert.set(fault);
    Logger.recordOutput("Intake/Shooting/State", motion.getState());
    Logger.recordOutput("Intake/Shooting/Failure", motion.getFailure());
  }
}
