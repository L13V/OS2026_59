package frc.robot.subsystems.hood;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;

/** Hood motor ownership and telemetry. Motion control awaits mechanism configuration. */
public class Hood extends SubsystemBase {
  private final LoggedMotor leftPivot;
  private final LoggedMotor rightPivot;

  public Hood(MotorIO leftPivotIO, MotorIO rightPivotIO) {
    leftPivot = new LoggedMotor("Hood/LeftPivot", leftPivotIO);
    rightPivot = new LoggedMotor("Hood/RightPivot", rightPivotIO);
  }

  @Override
  public void periodic() {
    leftPivot.periodic();
    rightPivot.periodic();
  }

  public void stop() {
    leftPivot.stop();
    rightPivot.stop();
  }
}
