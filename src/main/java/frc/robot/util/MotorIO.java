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
    public boolean positionControlConfigured = false;
    public boolean positionReferenced = false;
    public boolean velocityControlConfigured = false;
    public boolean voltageControlConfigured = false;
  }

  default void updateInputs(MotorIOInputs inputs) {}

  default void stop() {}

  default void setPositionRotations(double rotations) {}

  default void setVelocityRpm(double rpm) {}

  default void setVoltage(double volts) {}

  /** Sets a relative encoder reference only after the mechanism is physically positioned. */
  default boolean setPositionReference(double rotations) {
    return false;
  }
}
