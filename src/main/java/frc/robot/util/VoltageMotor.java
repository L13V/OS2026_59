package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;
import frc.robot.Constants.VoltageControlConfig;
import org.littletonrobotics.junction.Logger;

/** Voltage-controlled motor with logged feedback and configuration/connection checks. */
public final class VoltageMotor {
  private final MotorIO io;
  private final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();
  private final VoltageControlConfig config;
  private final String logPath;
  private final Alert disconnectedAlert;

  public VoltageMotor(String logPath, MotorIO io, VoltageControlConfig config) {
    this.logPath = logPath;
    this.io = io;
    this.config = config;
    disconnectedAlert = new Alert("Disconnected motor: " + logPath, AlertType.kError);
    stop();
  }

  public void updateInputs() {
    io.updateInputs(inputs);
    Logger.processInputs(logPath, inputs);
    disconnectedAlert.set(Constants.currentMode == Constants.Mode.REAL && !inputs.connected);
    Logger.recordOutput(logPath + "/Ready", isReady());
  }

  public boolean isReady() {
    return config.isConfigured() && inputs.connected && inputs.voltageControlConfigured;
  }

  public void setVoltage(double volts) {
    if (DriverStation.isEnabled() && isReady() && config.contains(volts)) {
      io.setVoltage(volts);
      Logger.recordOutput(logPath + "/TargetVolts", volts);
    } else {
      stop();
    }
  }

  public void stop() {
    io.stop();
    Logger.recordOutput(logPath + "/TargetVolts", 0.0);
  }
}
