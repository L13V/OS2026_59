package ramtech.os2026.subsystems.beltbed;

import com.ctre.phoenix6.StatusCode;
import org.littletonrobotics.junction.AutoLog;

public interface BeltBedIO {

    @AutoLog
    public static class BeltBedIOInputs {
        public StatusCode pivotSignalsOk = StatusCode.NodeIsInvalid;

        public boolean beltMotorConnected = false;
        public boolean beltMotorConfigured = false;

        public boolean pivotMotorConnected = false;
        public boolean pivotMotorConfigured = false;

        public double beltMotorVoltage = 0.0;
        public double beltMotorRps = 0.0;
        public double beltMotorSupplyCurrent = 0.0;

        public double pivotMotorVoltage = 0.0;
        public double pivotMotorRps = 0.0;
        public double pivotMotorSupplyCurrent = 0.0;
        public double pivotMotorPosition = 0.0;
    }

    public static enum BeltBedIORollerOutputMode {
        OFF, VOLTAGE
    }

    public static enum BeltBedIOPivotOutputMode {
        OFF, POSITION, VOLTAGE, INTAKE
    }

    @AutoLog
    public static class BeltBedIOOutputs {
        public BeltBedIORollerOutputMode beltMode = BeltBedIORollerOutputMode.OFF;
        public BeltBedIOPivotOutputMode pivotMode = BeltBedIOPivotOutputMode.OFF;
        public double beltVoltageSetpoint = 0.0;
        public double pivotPositionSetpoint = 0.0;

        public double pivotVoltage = 0.0;

    }

    default void updateInputs(BeltBedIOInputs inputs) {}

    default void applyOutputs(BeltBedIOOutputs outputs) {}
}
