package frc.robot.subsystems.beltbed;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;

/** BeltBed motor ownership and telemetry. Motion control awaits mechanism configuration. */
public class BeltBed extends SubsystemBase {
  private final LoggedMotor pivot;
  private final LoggedMotor roller;

  public BeltBed(MotorIO pivotIO, MotorIO rollerIO) {
    pivot = new LoggedMotor("BeltBed/Pivot", pivotIO);
    roller = new LoggedMotor("BeltBed/Roller", rollerIO);
  }

  @Override
  public void periodic() {
    pivot.periodic();
    roller.periodic();
  }

  public void stop() {
    pivot.stop();
    roller.stop();
  }
}
