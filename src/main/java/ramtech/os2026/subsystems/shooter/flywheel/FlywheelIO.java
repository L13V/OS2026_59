package ramtech.os2026.subsystems.shooter.flywheel;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelIO {

    @AutoLog
    public static class FlywheelIOInputs {
        public boolean leftAMotorConnected = false;
        public boolean leftAMotorConfigured = false;
        public boolean leftBMotorConnected = false;
        public boolean leftBMotorConfigured = false;

        public boolean rightAMotorConnected = false;
        public boolean rightAMotorConfigured = false;
        public boolean rightBMotorConnected = false;
        public boolean rightBMotorConfigured = false;

        public double leftAMotorVoltage = 0.0;
        public double leftAMotorRps = 0.0;
        public double leftAMotorSupplyCurrent = 0.0;
        public double leftBMotorVoltage = 0.0;
        public double leftBMotorRps = 0.0;
        public double leftBMotorSupplyCurrent = 0.0;

        public double rightAMotorVoltage = 0.0;
        public double rightAMotorRps = 0.0;
        public double rightAMotorSupplyCurrent = 0.0;
        public double rightBMotorVoltage = 0.0;
        public double rightBMotorRps = 0.0;
        public double rightBMotorSupplyCurrent = 0.0;

    }

    public static enum FlywheelIOOutputMode {
        OFF, VELOCITY, CALCULATED
    }

    @AutoLog
    public static class FlywheelIOOutputs {
        public FlywheelIOOutputMode mode = FlywheelIOOutputMode.CALCULATED;
        public double flywheelVelocitySetpoint = 0.0;
    }

    default void updateInputs(FlywheelIOInputs inputs) {}

    default void applyOutputs(FlywheelIOOutputs outputs) {}
}
