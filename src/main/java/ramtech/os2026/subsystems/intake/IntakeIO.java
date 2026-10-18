package ramtech.os2026.subsystems.intake;

import com.ctre.phoenix6.StatusCode;
import org.littletonrobotics.junction.AutoLog;

public interface IntakeIO {

    @AutoLog
    public static class IntakeIOInputs {
        public StatusCode rollerSignalsOk = StatusCode.NodeIsInvalid;

        public boolean leftRollerMotorConnected = false;
        public boolean leftRollerMotorConfigured = false;

        public boolean rightRollerMotorConnected = false;
        public boolean rightRollerMotorConfigured = false;

        public boolean leftDeployMotorConnected = false;
        public boolean leftDeployMotorConfigured = false;

        public boolean rightDeployMotorConnected = false;
        public boolean rightDeployMotorConfigured = false;

        public double leftRollerMotorVoltage = 0.0;
        public double leftRollerMotorRps = 0.0;
        public double leftRollerMotorSupplyCurrent = 0.0;

        public double rightRollerMotorVoltage = 0.0;
        public double rightRollerMotorRps = 0.0;
        public double rightRollerMotorSupplyCurrent = 0.0;

        public double leftDeployMotorVoltage = 0.0;
        public double leftDeployMotorRps = 0.0;
        public double leftDeployMotorSupplyCurrent = 0.0;
        public double leftDeployMotorPosition = 0.0;

        public double rightDeployMotorVoltage = 0.0;
        public double rightDeployMotorRps = 0.0;
        public double rightDeployMotorSupplyCurrent = 0.0;
        public double rightDeployMotorPosition = 0.0;
    }

    public static enum IntakeIORollerOutputMode {
        OFF, VOLTAGE
    }

    public static enum IntakeIODeployOutputMode {
        OFF, POSITION, OSCILLATE
    }

    @AutoLog
    public static class IntakeIOOutputs {
        public IntakeIORollerOutputMode rollerMode = IntakeIORollerOutputMode.OFF;
        public IntakeIODeployOutputMode deployMode = IntakeIODeployOutputMode.OFF;
        public double rollerVoltageSetpoint = 0.0;
        public double deployPositionSetpoint = 0.0;
        public double cosTimeSeconds = 0.0;
    }

    default void updateInputs(IntakeIOInputs inputs) {}

    default void applyOutputs(IntakeIOOutputs outputs) {}
}
