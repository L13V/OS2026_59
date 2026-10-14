package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;

/** Logs one motor under its owning subsystem. Outputs remain stopped during hardware setup. */
public final class LoggedMotor {
  private final MotorIO io;
  private final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();
  private final String logPath;
  private final Alert disconnectedAlert;

  public LoggedMotor(String logPath, MotorIO io) {
    this.logPath = logPath;
    this.io = io;
    disconnectedAlert = new Alert("Disconnected motor: " + logPath, AlertType.kError);
    stop();
  }

  public void periodic() {
    stop();
    io.updateInputs(inputs);
    Logger.processInputs(logPath, inputs);
    disconnectedAlert.set(Constants.currentMode == Constants.Mode.REAL && !inputs.connected);
  }

  public void stop() {
    io.stop();
  }
}
