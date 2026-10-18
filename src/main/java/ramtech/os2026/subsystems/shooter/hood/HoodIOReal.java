package ramtech.os2026.subsystems.shooter.hood;

import static ramtech.os2026.util.PhoenixUtil.*;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import ramtech.os2026.Constants.HoodConstants;
import ramtech.os2026.subsystems.shooter.ShotCalculator;
import ramtech.os2026.util.SparkUtil;

public class HoodIOReal implements HoodIO {
    // Motors
    private final SparkMax leftMotor = new SparkMax(HoodConstants.leftMotorID, MotorType.kBrushless); // Main Motor
    private final SparkMax rightMotor = new SparkMax(HoodConstants.rightMotorID, MotorType.kBrushless); // Main Motor

    // Configuration
    private final SparkMaxConfig leftMotorConfig = HoodConstants.leftMotorConfig;
    private final SparkMaxConfig rightMotorConfig = HoodConstants.rightMotorConfig;

    private boolean leftMotorConfigured = false;
    private boolean rightMotorConfigured = false;

    public HoodIOReal() {

        // Configure Motors
        leftMotorConfigured = SparkUtil.tryUntilOkWithStatus(leftMotor, 5, () -> leftMotor.configure(leftMotorConfig,
                ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

        rightMotorConfigured = SparkUtil.tryUntilOkWithStatus(rightMotor, 5, () -> rightMotor
                .configure(rightMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {

        // Configuration
        inputs.leftMotorConnected = leftMotor.getBusVoltage() != 0.0;
        inputs.leftMotorConfigured = leftMotorConfigured;
        inputs.leftMotorVoltage = leftMotor.getBusVoltage() * leftMotor.getAppliedOutput();
        inputs.leftMotorRps = leftMotor.getEncoder().getVelocity() / 60.0;
        inputs.leftMotorSupplyCurrent = leftMotor.getOutputCurrent();
        inputs.leftMotorPosition = leftMotor.getEncoder().getPosition();

        inputs.rightMotorConnected = rightMotor.getBusVoltage() != 0.0;
        inputs.rightMotorConfigured = rightMotorConfigured;
        inputs.rightMotorVoltage = rightMotor.getBusVoltage() * rightMotor.getAppliedOutput();
        inputs.rightMotorRps = rightMotor.getEncoder().getVelocity() / 60.0;
        inputs.rightMotorSupplyCurrent = rightMotor.getOutputCurrent();
        inputs.rightMotorPosition = rightMotor.getEncoder().getPosition();

    }

    @Override
    public void applyOutputs(HoodIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                leftMotor.stopMotor();
                rightMotor.stopMotor();

                break;
            case POSITION:
                leftMotor.getClosedLoopController().setSetpoint(outputs.positionSetpoint, ControlType.kPosition);
                rightMotor.resumeFollowerMode();
                break;
            case CALCULATED:
                leftMotor.getClosedLoopController().setSetpoint(
                        ShotCalculator.getInstance().getLatest().hoodAngle() - ShotCalculator.hoodMinAngle,
                        ControlType.kPosition);
            default:
                break;
        }
    }
}
