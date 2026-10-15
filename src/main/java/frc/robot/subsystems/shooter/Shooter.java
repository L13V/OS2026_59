package frc.robot.subsystems.shooter;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.shooter.DrumCalculator.ShotParameters;
import frc.robot.util.LoggedMotor;
import frc.robot.util.MotorIO;
import frc.robot.util.RobotState;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/** Uses the current field pose for shot calculations. Motor control awaits mechanism tuning. */
public class Shooter extends SubsystemBase {
  private final LoggedMotor drumLeftA;
  private final LoggedMotor drumLeftB;
  private final LoggedMotor drumRightA;
  private final LoggedMotor drumRightB;
  private final Supplier<Pose2d> poseSupplier;
  private final DrumCalculator calculator = DrumCalculator.getInstance();

  public Shooter(
      MotorIO drumLeftAIO, MotorIO drumLeftBIO, MotorIO drumRightAIO, MotorIO drumRightBIO) {
    this(
        drumLeftAIO,
        drumLeftBIO,
        drumRightAIO,
        drumRightBIO,
        () -> RobotState.getInstance().getRobotPose());
  }

  public Shooter(
      MotorIO drumLeftAIO,
      MotorIO drumLeftBIO,
      MotorIO drumRightAIO,
      MotorIO drumRightBIO,
      Supplier<Pose2d> poseSupplier) {
    this.poseSupplier = poseSupplier;
    drumLeftA = new LoggedMotor("Shooter/DrumLeftA", drumLeftAIO);
    drumLeftB = new LoggedMotor("Shooter/DrumLeftB", drumLeftBIO);
    drumRightA = new LoggedMotor("Shooter/DrumRightA", drumRightAIO);
    drumRightB = new LoggedMotor("Shooter/DrumRightB", drumRightBIO);
  }

  @Override
  public void periodic() {
    // Drive and vision are registered before Shooter, so this includes this loop's pose updates.
    Pose2d robotPose = poseSupplier.get();
    calculator.update(robotPose);
    Logger.recordOutput("Shooter/RobotPose", robotPose);
    calculator.publishShotParameters();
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

  public ShotParameters getShotParameters() {
    return calculator.getLatest();
  }
}
