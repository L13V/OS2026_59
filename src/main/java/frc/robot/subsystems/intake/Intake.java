package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;

/** Intake motor ownership and telemetry. Motion control awaits mechanism configuration. */
public class Intake extends SubsystemBase {
  private final LoggedMotor leftDeploy;
  private final LoggedMotor rightDeploy;
  private final LoggedMotor leftRoller;
  private final LoggedMotor rightRoller;

  public Intake(
      MotorIO leftDeployIO, MotorIO rightDeployIO, MotorIO leftRollerIO, MotorIO rightRollerIO) {
    leftDeploy = new LoggedMotor("Intake/LeftDeploy", leftDeployIO);
    rightDeploy = new LoggedMotor("Intake/RightDeploy", rightDeployIO);
    leftRoller = new LoggedMotor("Intake/LeftRoller", leftRollerIO);
    rightRoller = new LoggedMotor("Intake/RightRoller", rightRollerIO);
  }

  @Override
  public void periodic() {
    leftDeploy.periodic();
    rightDeploy.periodic();
    leftRoller.periodic();
    rightRoller.periodic();
  }

  public void stop() {
    leftDeploy.stop();
    rightDeploy.stop();
    leftRoller.stop();
    rightRoller.stop();
  }
}
