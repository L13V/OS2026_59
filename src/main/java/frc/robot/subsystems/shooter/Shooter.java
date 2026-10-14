package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;

/** Shooter motor ownership and telemetry. Motion control awaits mechanism configuration. */
public class Shooter extends SubsystemBase {
  private final LoggedMotor drumLeftA;
  private final LoggedMotor drumLeftB;
  private final LoggedMotor drumRightA;
  private final LoggedMotor drumRightB;

  public Shooter(
      MotorIO drumLeftAIO, MotorIO drumLeftBIO, MotorIO drumRightAIO, MotorIO drumRightBIO) {
    drumLeftA = new LoggedMotor("Shooter/DrumLeftA", drumLeftAIO);
    drumLeftB = new LoggedMotor("Shooter/DrumLeftB", drumLeftBIO);
    drumRightA = new LoggedMotor("Shooter/DrumRightA", drumRightAIO);
    drumRightB = new LoggedMotor("Shooter/DrumRightB", drumRightBIO);
  }

  @Override
  public void periodic() {
    drumLeftA.periodic();
    drumLeftB.periodic();
    drumRightA.periodic();
    drumRightB.periodic();
  }

  public void stop() {
    drumLeftA.stop();
    drumLeftB.stop();
    drumRightA.stop();
    drumRightB.stop();
  }
}
