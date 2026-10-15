package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;
import frc.robot.util.MotorIO;
import frc.robot.util.PositionMotor;
import org.littletonrobotics.junction.Logger;

/** Two mechanically independent deploy axes, each with its own position controller. */
public class Intake extends SubsystemBase {
  public enum Position {
    IN,
    OUT
  }

  private final PositionMotor leftDeploy;
  private final PositionMotor rightDeploy;
  private final IntakeRollers rollers;
  private boolean positionSequenceActive;
  private boolean positionSequenceFailed;

  public Intake(
      MotorIO leftDeployIO, MotorIO rightDeployIO, MotorIO leftRollerIO, MotorIO rightRollerIO) {
    leftDeploy =
        new PositionMotor("Intake/LeftDeploy", leftDeployIO, IntakeConstants.leftDeployControl);
    rightDeploy =
        new PositionMotor("Intake/RightDeploy", rightDeployIO, IntakeConstants.rightDeployControl);
    rollers =
        new IntakeRollers(
            leftRollerIO,
            rightRollerIO,
            IntakeConstants.leftRollerControl,
            IntakeConstants.rightRollerControl,
            IntakeConstants.rollerIdleVolts,
            IntakeConstants.rollerIntakeVolts,
            IntakeConstants.rollerShootingVolts,
            IntakeConstants.rollerReverseVolts,
            IntakeConstants.rollerRampVoltsPerSecond,
            IntakeConstants.rollerRampDownVoltsPerSecond,
            IntakeConstants.rollerRampMaxStepSeconds);
  }

  @Override
  public void periodic() {
    leftDeploy.periodic();
    rightDeploy.periodic();
    if (!isDeployReady()) {
      stopDeploy();
    }
    rollers.periodic();
    Logger.recordOutput("Intake/DeployReady", isDeployReady());
    Logger.recordOutput("Intake/BothSidesAtTarget", atPosition());
  }

  public boolean isDeployReady() {
    return leftDeploy.isReady() && rightDeploy.isReady();
  }

  public boolean canMoveTo(Position position) {
    return leftDeploy.canMoveTo(leftTarget(position))
        && rightDeploy.canMoveTo(rightTarget(position));
  }

  public boolean setPosition(Position position) {
    boolean accepted = setDeployPositions(leftTarget(position), rightTarget(position));
    if (accepted) Logger.recordOutput("Intake/RequestedPosition", position);
    return accepted;
  }

  /** Separate motor-shaft targets, used for the gradual shooting sweep. */
  public boolean setDeployPositions(double leftRotations, double rightRotations) {
    if (!leftDeploy.canMoveTo(leftRotations) || !rightDeploy.canMoveTo(rightRotations)) {
      stopDeploy();
      return false;
    }
    boolean leftAccepted = leftDeploy.setPosition(leftRotations);
    boolean rightAccepted = rightDeploy.setPosition(rightRotations);
    if (!leftAccepted || !rightAccepted) {
      stopDeploy();
      return false;
    }
    return true;
  }

  public double getLeftDeployRotations() {
    return leftDeploy.getPositionRotations();
  }

  public double getRightDeployRotations() {
    return rightDeploy.getPositionRotations();
  }

  public void setPositionSequenceActive(boolean active) {
    positionSequenceActive = active;
    if (active) positionSequenceFailed = false;
  }

  public boolean isPositionSequenceActive() {
    return positionSequenceActive;
  }

  public void finishPositionSequence(boolean successful) {
    positionSequenceActive = false;
    positionSequenceFailed = !successful;
  }

  public boolean hasPositionSequenceFailed() {
    return positionSequenceFailed;
  }

  public boolean atPosition() {
    return leftDeploy.atTarget() && rightDeploy.atTarget();
  }

  public boolean atPosition(Position position) {
    return leftDeploy.atPosition(leftTarget(position))
        && rightDeploy.atPosition(rightTarget(position));
  }

  /** Place BOTH intake sides fully IN while disabled before calling this. */
  public boolean establishInReference() {
    boolean leftReferenced = leftDeploy.establishReference(IntakeConstants.leftInRotations);
    boolean rightReferenced = rightDeploy.establishReference(IntakeConstants.rightInRotations);
    return leftReferenced && rightReferenced;
  }

  private static double leftTarget(Position position) {
    return position == Position.IN
        ? IntakeConstants.leftInRotations
        : IntakeConstants.leftOutRotations;
  }

  private static double rightTarget(Position position) {
    return position == Position.IN
        ? IntakeConstants.rightInRotations
        : IntakeConstants.rightOutRotations;
  }

  public void stopDeploy() {
    leftDeploy.stop();
    rightDeploy.stop();
  }

  /** Hold true for intake speed; false returns to the enabled idle speed. */
  public void requestIntakeSpeed(boolean requested) {
    rollers.requestIntakeSpeed(requested);
  }

  public void setShooting(boolean shooting) {
    rollers.setShooting(shooting);
  }

  public void requestReverse(boolean requested) {
    rollers.requestReverse(requested);
  }

  public void stopRollers() {
    rollers.stop();
  }

  public void stop() {
    stopDeploy();
    stopRollers();
  }
}
