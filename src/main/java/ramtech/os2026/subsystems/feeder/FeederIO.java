package ramtech.os2026.subsystems.feeder;

import org.littletonrobotics.junction.AutoLog;

public interface FeederIO {

    @AutoLog
    public static class FeederIOInputs {
        public boolean feederLeftMotorConnected = false;
        public boolean feederLeftMotorConfigured = false;

        public boolean feederRightMotorConnected = false;
        public boolean feederRightMotorConfigured = false;

        public double feederLeftMotorVoltage = 0.0;
        public double feederLeftMotorRps = 0.0;
        public double feederLeftMotorSupplyCurrent = 0.0;

        public double feederRightMotorVoltage = 0.0;
        public double feederRightMotorRps = 0.0;
        public double feederRightMotorSupplyCurrent = 0.0;

    }

    public static enum FeederIOOutputMode {
        OFF, VOLTAGE
    }

    @AutoLog
    public static class FeederIOOutputs {
        public FeederIOOutputMode mode = FeederIOOutputMode.OFF;
        public double feederVoltageSetpoint = 0.0;
    }

    default void updateInputs(FeederIOInputs inputs) {}

    default void applyOutputs(FeederIOOutputs outputs) {}
}
