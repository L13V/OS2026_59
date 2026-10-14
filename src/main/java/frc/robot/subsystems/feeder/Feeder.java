package frc.robot.subsystems.feeder;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;

/** Feeder motor ownership and telemetry. Motion control awaits mechanism configuration. */
public class Feeder extends SubsystemBase {
  private final LoggedMotor leftRoller;
  private final LoggedMotor rightRoller;

  public Feeder(MotorIO leftRollerIO, MotorIO rightRollerIO) {
    leftRoller = new LoggedMotor("Feeder/LeftRoller", leftRollerIO);
    rightRoller = new LoggedMotor("Feeder/RightRoller", rightRollerIO);
  }

  @Override
  public void periodic() {
    leftRoller.periodic();
    rightRoller.periodic();
  }

  public void stop() {
    leftRoller.stop();
    rightRoller.stop();
  }
}
