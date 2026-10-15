package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;
import frc.robot.Constants.PositionControlConfig;
import org.littletonrobotics.junction.Logger;

/** One independently tuned position axis, with an explicit reference for its motor encoder. */
public final class PositionMotor {
  private final MotorIO io;
  private final PositionControlConfig config;
  private final String logPath;
  private final Alert disconnectedAlert;
  private final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();
  private double targetRotations = Double.NaN;

  public PositionMotor(String logPath, MotorIO io, PositionControlConfig config) {
    this.logPath = logPath;
    this.io = io;
    this.config = config;
    disconnectedAlert = new Alert("Disconnected motor: " + logPath, AlertType.kError);
    stop();
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs(logPath, inputs);
    disconnectedAlert.set(Constants.currentMode == Constants.Mode.REAL && !inputs.connected);
    if (DriverStation.isDisabled() || !isReady()) {
      stop();
    } else if (config.contains(targetRotations)) {
      io.setPositionRotations(targetRotations);
    } else {
      io.stop();
    }
    Logger.recordOutput(logPath + "/Ready", isReady());
    Logger.recordOutput(logPath + "/TargetRotations", targetRotations);
    Logger.recordOutput(logPath + "/AtTarget", atTarget());
  }

  public boolean isReady() {
    return config.isConfigured()
        && inputs.connected
        && inputs.positionControlConfigured
        && inputs.positionReferenced
        && Double.isFinite(inputs.positionRotations)
        && Double.isFinite(inputs.velocityRpm);
  }

  public boolean canMoveTo(double rotations) {
    return isReady() && config.contains(rotations);
  }

  public boolean setPosition(double rotations) {
    if (DriverStation.isDisabled() || !canMoveTo(rotations)) {
      stop();
      return false;
    }
    targetRotations = rotations;
    return true;
  }

  public boolean atTarget() {
    return atPosition(targetRotations);
  }

  public boolean atPosition(double rotations) {
    return canMoveTo(rotations)
        && Math.abs(inputs.positionRotations - rotations) <= config.positionToleranceRotations()
        && Math.abs(inputs.velocityRpm) <= config.velocityToleranceRpm();
  }

  public double getPositionRotations() {
    return inputs.positionRotations;
  }

  /** Operator must place the disabled mechanism at the documented reference first. */
  public boolean establishReference(double rotations) {
    stop();
    if (!DriverStation.isDisabled() || !config.contains(rotations)) return false;
    inputs.positionReferenced = false;
    return io.setPositionReference(rotations);
  }

  public void stop() {
    targetRotations = Double.NaN;
    io.stop();
  }
}
