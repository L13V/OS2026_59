package ramtech.os2026.subsystems.shooter.hood;

import org.littletonrobotics.junction.AutoLog;

public interface HoodIO {

    @AutoLog
    public static class HoodIOInputs {
        public boolean leftMotorConnected = false;
        public boolean leftMotorConfigured = false;

        public boolean rightMotorConnected = false;
        public boolean rightMotorConfigured = false;

        public double leftMotorVoltage = 0.0;
        public double leftMotorRps = 0.0;
        public double leftMotorSupplyCurrent = 0.0;
        public double leftMotorPosition = 0.0;

        public double rightMotorVoltage = 0.0;
        public double rightMotorRps = 0.0;
        public double rightMotorSupplyCurrent = 0.0;
        public double rightMotorPosition = 0.0;
    }

    public static enum HoodIOOutputMode {
        OFF, POSITION, CALCULATED
    }

    @AutoLog
    public static class HoodIOOutputs {
        public HoodIOOutputMode mode = HoodIOOutputMode.CALCULATED;
        public double positionSetpoint = 0.0;
    }

    default void updateInputs(HoodIOInputs inputs) {}

    default void applyOutputs(HoodIOOutputs outputs) {}
}
