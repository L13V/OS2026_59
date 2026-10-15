package frc.robot.subsystems.intake;

import frc.robot.Constants.VelocityControlConfig;
import frc.robot.util.MotorIO;
import frc.robot.util.VelocityMotor;
import org.littletonrobotics.junction.Logger;

/** Two Kraken velocity loops with enabled idle and button-held intake speeds. */
public final class IntakeRollers {
  private final VelocityMotor left;
  private final VelocityMotor right;
  private final double idleRpm;
  private final double intakeRpm;
  private final boolean speedsConfigured;
  private boolean intaking;
  private boolean stopped;

  public IntakeRollers(
      MotorIO leftIO,
      MotorIO rightIO,
      VelocityControlConfig leftConfig,
      VelocityControlConfig rightConfig,
      double idleRpm,
      double intakeRpm) {
    left = new VelocityMotor("Intake/LeftRoller", leftIO, leftConfig);
    right = new VelocityMotor("Intake/RightRoller", rightIO, rightConfig);
    this.idleRpm = idleRpm;
    this.intakeRpm = intakeRpm;
    speedsConfigured =
        leftConfig.contains(idleRpm)
            && leftConfig.contains(intakeRpm)
            && rightConfig.contains(idleRpm)
            && rightConfig.contains(intakeRpm);
  }

  public void periodic() {
    double rpm = !stopped && speedsConfigured ? (intaking ? intakeRpm : idleRpm) : Double.NaN;
    left.periodic(rpm);
    right.periodic(rpm);
    if (!left.isReady() || !right.isReady()) {
      left.stop();
      right.stop();
    }
    Logger.recordOutput("Intake/IntakeSpeedRequested", intaking);
    Logger.recordOutput("Intake/RollerSpeedsConfigured", speedsConfigured);
  }

  public void requestIntakeSpeed(boolean requested) {
    intaking = requested;
    stopped = false;
  }

  public void stop() {
    stopped = true;
    left.stop();
    right.stop();
  }
}
