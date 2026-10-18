package ramtech.os2026.subsystems.shooter.flywheel;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import ramtech.os2026.Constants.FlywheelConstants;
import ramtech.os2026.subsystems.shooter.ShotCalculator;
import ramtech.os2026.util.SparkUtil;

public class FlywheelIOReal implements FlywheelIO {
    // Motors
    private final SparkMax leftAMotor = new SparkMax(FlywheelConstants.leftAMotorID, MotorType.kBrushless); // Main Motor
    private final SparkMax leftBMotor = new SparkMax(FlywheelConstants.leftBMotorID, MotorType.kBrushless); // Main Motor

    private final SparkMax rightAMotor = new SparkMax(FlywheelConstants.rightAMotorID, MotorType.kBrushless); // Main Motor
    private final SparkMax rightBMotor = new SparkMax(FlywheelConstants.rightBMotorID, MotorType.kBrushless); // Main Motor

    // Configuration
    private final SparkMaxConfig leftAMotorConfig = FlywheelConstants.leftAMotorConfig;
    private final SparkMaxConfig leftBMotorConfig = FlywheelConstants.leftBMotorConfig;
    private boolean leftAMotorConfigured = false;
    private boolean leftBMotorConfigured = false;

    private final SparkMaxConfig rightAMotorConfig = FlywheelConstants.rightAMotorConfig;
    private final SparkMaxConfig rightBMotorConfig = FlywheelConstants.rightBMotorConfig;
    private boolean rightAMotorConfigured = false;
    private boolean rightBMotorConfigured = false;

    public FlywheelIOReal() {
        // Configure Motors

        leftAMotorConfigured = SparkUtil.tryUntilOkWithStatus(leftAMotor, 5, () -> leftAMotor
                .configure(leftAMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));
        leftBMotorConfigured = SparkUtil.tryUntilOkWithStatus(leftBMotor, 5, () -> leftBMotor
                .configure(leftBMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));
        rightAMotorConfigured = SparkUtil.tryUntilOkWithStatus(rightAMotor, 5, () -> rightAMotor
                .configure(rightAMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));
        rightBMotorConfigured = SparkUtil.tryUntilOkWithStatus(rightBMotor, 5, () -> rightBMotor
                .configure(rightBMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

    }

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        // Configuration
        inputs.leftAMotorConnected = leftAMotor.getBusVoltage() != 0.0;
        inputs.leftAMotorConfigured = leftAMotorConfigured;
        inputs.leftAMotorVoltage = leftAMotor.getBusVoltage() * leftAMotor.getAppliedOutput();
        inputs.leftAMotorRps = leftAMotor.getEncoder().getVelocity() / -60.0;
        inputs.leftAMotorSupplyCurrent = leftAMotor.getOutputCurrent();

        inputs.leftBMotorConnected = leftBMotor.getBusVoltage() != 0.0;
        inputs.leftBMotorConfigured = leftBMotorConfigured;
        inputs.leftBMotorVoltage = leftBMotor.getBusVoltage() * leftBMotor.getAppliedOutput();
        inputs.leftBMotorRps = leftBMotor.getEncoder().getVelocity() / -60.0;
        inputs.leftBMotorSupplyCurrent = leftBMotor.getOutputCurrent();

        inputs.rightAMotorConnected = rightAMotor.getBusVoltage() != 0.0;
        inputs.rightAMotorConfigured = rightAMotorConfigured;
        inputs.rightAMotorVoltage = rightAMotor.getBusVoltage() * rightAMotor.getAppliedOutput();
        inputs.rightAMotorRps = rightAMotor.getEncoder().getVelocity() / -60.0;
        inputs.rightAMotorSupplyCurrent = rightAMotor.getOutputCurrent();

        inputs.rightBMotorConnected = rightBMotor.getBusVoltage() != 0.0;
        inputs.rightBMotorConfigured = rightBMotorConfigured;
        inputs.rightBMotorVoltage = rightBMotor.getBusVoltage() * rightBMotor.getAppliedOutput();
        inputs.rightBMotorRps = rightBMotor.getEncoder().getVelocity() / -60.0;
        inputs.rightBMotorSupplyCurrent = rightBMotor.getOutputCurrent();

    }

    @Override
    public void applyOutputs(FlywheelIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                leftAMotor.stopMotor();
                leftBMotor.stopMotor();
                rightAMotor.stopMotor();
                rightBMotor.stopMotor();
                break;
            case VELOCITY:
                leftAMotor.getClosedLoopController().setSetpoint(outputs.flywheelVelocitySetpoint * -60.0,
                        ControlType.kVelocity);
                leftBMotor.resumeFollowerMode();
                rightAMotor.resumeFollowerMode();
                rightBMotor.resumeFollowerMode();
                break;
            case CALCULATED:
                leftAMotor.getClosedLoopController().setSetpoint(
                        ShotCalculator.getInstance().getLatest().flyWheelVelocity() * -60.0, ControlType.kVelocity);
                leftBMotor.resumeFollowerMode();
                rightAMotor.resumeFollowerMode();
                rightBMotor.resumeFollowerMode();
                break;
            default:
                break;
        }
    }
}
