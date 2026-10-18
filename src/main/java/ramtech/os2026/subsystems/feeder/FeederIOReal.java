package ramtech.os2026.subsystems.feeder;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import ramtech.os2026.Constants.FeederConstants;
import ramtech.os2026.util.DynamicRateLimiter;
import ramtech.os2026.util.SparkUtil;

public class FeederIOReal implements FeederIO {
    // Motors
    private final SparkMax leftMotor = new SparkMax(FeederConstants.feederLeftMotorID, MotorType.kBrushless); // Main Motor
    private final SparkMax rightMotor = new SparkMax(FeederConstants.feederRightMotorID, MotorType.kBrushless); // Main Motor

    // Configuration
    private final SparkMaxConfig feederLeftMotorConfig = FeederConstants.feederLeftMotorConfig;
    private boolean feederLeftMotorConfigured = false;
    private final SparkMaxConfig feederRightMotorConfig = FeederConstants.feederRightMotorConfig;
    private boolean feederRightMotorConfigured = false;

    private final DynamicRateLimiter slewRate = new DynamicRateLimiter(0);

    public FeederIOReal() {
        // Configure Motors

        feederLeftMotorConfigured = SparkUtil.tryUntilOkWithStatus(leftMotor, 5, () -> leftMotor
                .configure(feederLeftMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

        feederRightMotorConfigured = SparkUtil.tryUntilOkWithStatus(rightMotor, 5, () -> rightMotor
                .configure(feederRightMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));
    }

    @Override
    public void updateInputs(FeederIOInputs inputs) {
        // Configuration
        inputs.feederLeftMotorConnected = leftMotor.getBusVoltage() != 0.0;
        inputs.feederLeftMotorConfigured = feederLeftMotorConfigured;
        inputs.feederLeftMotorVoltage = leftMotor.getBusVoltage() * leftMotor.getAppliedOutput();
        inputs.feederLeftMotorRps = leftMotor.getEncoder().getVelocity() / 60.0;
        inputs.feederLeftMotorSupplyCurrent = leftMotor.getOutputCurrent();

        inputs.feederRightMotorConnected = rightMotor.getBusVoltage() != 0.0;
        inputs.feederRightMotorConfigured = feederRightMotorConfigured;
        inputs.feederRightMotorVoltage = rightMotor.getBusVoltage() * rightMotor.getAppliedOutput();
        inputs.feederRightMotorRps = rightMotor.getEncoder().getVelocity() / 60.0;
        inputs.feederRightMotorSupplyCurrent = rightMotor.getOutputCurrent();

    }

    @Override
    public void applyOutputs(FeederIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                leftMotor.stopMotor();
                rightMotor.stopMotor();
                slewRate.reset(0);
                break;
            case VOLTAGE:
                leftMotor.setVoltage(slewRate.calculate(outputs.feederVoltageSetpoint, 24, 10000000));
                rightMotor.resumeFollowerMode();
                break;
            default:
                break;
        }
    }
}
