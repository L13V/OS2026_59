package frc.robot.util;

import org.littletonrobotics.junction.AutoLog;

/** Hardware interface for mechanism motors. Encoder values are motor-shaft units. */
public interface MotorIO {
  @AutoLog
  class MotorIOInputs {
    public boolean connected = false;
    public double positionRotations = 0.0;
    public double velocityRpm = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  default void updateInputs(MotorIOInputs inputs) {}

  default void stop() {}
}
