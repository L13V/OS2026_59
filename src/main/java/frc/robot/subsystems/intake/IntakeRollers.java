package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.VoltageControlConfig;
import frc.robot.util.DynamicRateLimiter;
import frc.robot.util.MotorIO;
import frc.robot.util.VoltageMotor;
import org.littletonrobotics.junction.Logger;

/** Two Kraken rollers with shared voltage requests and independent controller protection. */
public final class IntakeRollers {
  private final VoltageMotor left;
  private final VoltageMotor right;
  private final double idleVolts;
  private final double intakeVolts;
  private final double shootingVolts;
  private final double reverseVolts;
  private final boolean outputsConfigured;
  private final DynamicRateLimiter limiter;
  private final double rampUpVoltsPerSecond;
  private final double rampDownVoltsPerSecond;
  private boolean intaking;
  private boolean shooting;
  private boolean reversing;
  private boolean stopped;

  public IntakeRollers(
      MotorIO leftIO,
      MotorIO rightIO,
      VoltageControlConfig leftConfig,
      VoltageControlConfig rightConfig,
      double idleVolts,
      double intakeVolts,
      double shootingVolts,
      double reverseVolts,
      double rampVoltsPerSecond,
      double rampDownVoltsPerSecond,
      double maxRampStepSeconds) {
    left = new VoltageMotor("Intake/LeftRoller", leftIO, leftConfig);
    right = new VoltageMotor("Intake/RightRoller", rightIO, rightConfig);
    this.idleVolts = idleVolts;
    this.intakeVolts = intakeVolts;
    this.shootingVolts = shootingVolts;
    this.reverseVolts = reverseVolts;
    this.rampUpVoltsPerSecond = rampVoltsPerSecond;
    this.rampDownVoltsPerSecond = rampDownVoltsPerSecond;
    outputsConfigured =
        leftConfig.contains(idleVolts)
            && leftConfig.contains(intakeVolts)
            && leftConfig.contains(shootingVolts)
            && leftConfig.contains(reverseVolts)
            && rightConfig.contains(idleVolts)
            && rightConfig.contains(intakeVolts)
            && rightConfig.contains(shootingVolts)
            && rightConfig.contains(reverseVolts)
            && Double.isFinite(rampVoltsPerSecond)
            && rampVoltsPerSecond > 0.0
            && Double.isFinite(rampDownVoltsPerSecond)
            && rampDownVoltsPerSecond > 0.0
            && Double.isFinite(maxRampStepSeconds)
            && maxRampStepSeconds > 0.0;
    limiter = outputsConfigured ? new DynamicRateLimiter(0.0, maxRampStepSeconds) : null;
  }

  public void periodic() {
    // Read both controllers before issuing either output, so a failed side stops the pair.
    left.updateInputs();
    right.updateInputs();
    double requestedVolts =
        reversing ? reverseVolts : shooting ? shootingVolts : intaking ? intakeVolts : idleVolts;
    Logger.recordOutput("Intake/IntakeSpeedRequested", intaking);
    Logger.recordOutput("Intake/Rollers/Shooting", shooting);
    Logger.recordOutput("Intake/Rollers/Reversing", reversing);
    Logger.recordOutput("Intake/Rollers/OutputsConfigured", outputsConfigured);
    Logger.recordOutput("Intake/Rollers/RequestedVolts", stopped ? 0.0 : requestedVolts);
    if (DriverStation.isDisabled()
        || stopped
        || !outputsConfigured
        || !left.isReady()
        || !right.isReady()) {
      stopOutputs();
      return;
    }
    double volts = limiter.calculate(requestedVolts, rampUpVoltsPerSecond, rampDownVoltsPerSecond);
    left.setVoltage(volts);
    right.setVoltage(volts);
  }

  /** Retains the existing button-request API; requests now select voltage instead of RPM. */
  public void requestIntakeSpeed(boolean requested) {
    intaking = requested;
    stopped = false;
  }

  public void setShooting(boolean requested) {
    if (shooting != requested) stopped = false;
    shooting = requested;
  }

  public void requestReverse(boolean requested) {
    reversing = requested;
    stopped = false;
  }

  public void stop() {
    stopped = true;
    stopOutputs();
  }

  private void stopOutputs() {
    left.stop();
    right.stop();
    if (limiter != null) limiter.reset(0.0);
  }
}
