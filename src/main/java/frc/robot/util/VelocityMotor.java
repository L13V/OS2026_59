package frc.robot.util;

import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants;
import frc.robot.Constants.VelocityControlConfig;
import org.littletonrobotics.junction.Logger;

/** Logs measured and requested RPM for one independently controlled roller. */
public final class VelocityMotor {
  private final MotorIO io;
  private final VelocityControlConfig config;
  private final String logPath;
  private final Alert disconnectedAlert;
  private final MotorIOInputsAutoLogged inputs = new MotorIOInputsAutoLogged();

  public VelocityMotor(String logPath, MotorIO io, VelocityControlConfig config) {
    this.logPath = logPath;
    this.io = io;
    this.config = config;
    disconnectedAlert = new Alert("Disconnected motor: " + logPath, AlertType.kError);
    stop();
  }

  public void periodic(double rpm) {
    io.updateInputs(inputs);
    Logger.processInputs(logPath, inputs);
    disconnectedAlert.set(Constants.currentMode == Constants.Mode.REAL && !inputs.connected);
    if (DriverStation.isEnabled() && isReady() && config.contains(rpm)) {
      io.setVelocityRpm(rpm);
    } else {
      stop();
    }
    Logger.recordOutput(logPath + "/RequestedRpm", rpm);
    Logger.recordOutput(logPath + "/Ready", isReady());
  }

  public boolean isReady() {
    return config.isConfigured()
        && inputs.connected
        && inputs.velocityControlConfigured
        && Double.isFinite(inputs.velocityRpm);
  }

  public void stop() {
    io.stop();
  }
}
