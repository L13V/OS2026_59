package frc.robot.subsystems.beltbed;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.BeltBedConstants;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;
import frc.robot.util.PositionMotor;
import org.littletonrobotics.junction.Logger;

/** Belt-bed pivot position control and independent roller telemetry. */
public class BeltBed extends SubsystemBase {
  public enum Position {
    DOWN,
    UP
  }

  private final PositionMotor pivot;
  private final LoggedMotor roller;

  public BeltBed(MotorIO pivotIO, MotorIO rollerIO) {
    pivot = new PositionMotor("BeltBed/Pivot", pivotIO, BeltBedConstants.pivotControl);
    roller = new LoggedMotor("BeltBed/Roller", rollerIO);
  }

  @Override
  public void periodic() {
    pivot.periodic();
    roller.periodic();
  }

  public boolean isPivotConfigured() {
    return BeltBedConstants.pivotControl.isConfigured();
  }

  public boolean isPivotReady() {
    return pivot.isReady();
  }

  public boolean canMoveTo(Position position) {
    return pivot.canMoveTo(target(position));
  }

  public boolean setPosition(Position position) {
    boolean accepted = setPivotPositionRotations(target(position));
    if (accepted) Logger.recordOutput("BeltBed/RequestedPosition", position);
    return accepted;
  }

  public boolean setPivotPositionRotations(double rotations) {
    return pivot.setPosition(rotations);
  }

  public double getPivotRotations() {
    return pivot.getPositionRotations();
  }

  public boolean atPosition() {
    return pivot.atTarget();
  }

  public boolean atPosition(Position position) {
    return pivot.atPosition(target(position));
  }

  /** Place the bed fully DOWN while disabled before calling this. */
  public boolean establishDownReference() {
    return pivot.establishReference(BeltBedConstants.downRotations);
  }

  private static double target(Position position) {
    return position == Position.DOWN
        ? BeltBedConstants.downRotations
        : BeltBedConstants.upRotations;
  }

  public void stopPivot() {
    pivot.stop();
  }

  public void stop() {
    stopPivot();
    roller.stop();
  }
}
