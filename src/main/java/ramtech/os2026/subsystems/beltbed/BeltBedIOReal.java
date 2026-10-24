package ramtech.os2026.subsystems.beltbed;

import static ramtech.os2026.util.PhoenixUtil.*;
import static ramtech.os2026.util.PhoenixUtil.tryUntilOkWithStatus;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import ramtech.os2026.Constants.BeltBedConstants;
import ramtech.os2026.Constants.IntakeConstants;
import ramtech.os2026.RobotState;
import ramtech.os2026.util.DynamicRateLimiter;
import ramtech.os2026.util.SparkUtil;

public class BeltBedIOReal implements BeltBedIO {
    // Motors
    private final SparkMax rollerMotor = new SparkMax(BeltBedConstants.rollerID, MotorType.kBrushless); // Main Motor
    private final DynamicRateLimiter slewRate = new DynamicRateLimiter(0);

    private final TalonFX pivotMotor = new TalonFX(BeltBedConstants.pivotID); // Secondary Motor

    // Configuration
    private final SparkMaxConfig rollerMotorConfig = BeltBedConstants.rollerConfig;
    private boolean rollerMotorConfigured = false;
    private final TalonFXConfiguration pivotMotorConfig = BeltBedConstants.pivotConfig;
    private boolean pivotMotorConfigured = false;

    private final StatusSignal<Voltage> pivotMotorVoltageSig;
    private final StatusSignal<AngularVelocity> pivotMotorVelocitySig;
    private final StatusSignal<Current> pivotMotorCurrentSig;
    private final StatusSignal<Angle> pivotMotorPositionSig;

    // Control Methods
    private final PositionVoltage pivotPosition = new PositionVoltage(0.0);

    public BeltBedIOReal() {

        // Configure Motors
        rollerMotorConfigured = SparkUtil.tryUntilOkWithStatus(rollerMotor, 5, () -> rollerMotor
                .configure(rollerMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

        pivotMotorConfigured = tryUntilOkWithStatus(5,
                () -> pivotMotor.getConfigurator().apply(pivotMotorConfig, 0.25));

        pivotMotorVoltageSig = pivotMotor.getMotorVoltage();
        pivotMotorVelocitySig = pivotMotor.getVelocity();
        pivotMotorPositionSig = pivotMotor.getPosition();
        pivotMotorCurrentSig = pivotMotor.getSupplyCurrent();

        BaseStatusSignal.setUpdateFrequencyForAll(50.0, pivotMotorVoltageSig, pivotMotorVelocitySig,
                pivotMotorCurrentSig, pivotMotorPositionSig);

        pivotMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(BeltBedIOInputs inputs) {
        inputs.pivotSignalsOk = BaseStatusSignal.refreshAll(pivotMotorVoltageSig, pivotMotorVelocitySig,
                pivotMotorCurrentSig, pivotMotorPositionSig);

        // Configuration
        inputs.beltMotorConnected = rollerMotor.getBusVoltage() != 0.0;
        inputs.beltMotorConfigured = rollerMotorConfigured;
        inputs.beltMotorVoltage = rollerMotor.getBusVoltage() * rollerMotor.getAppliedOutput();
        inputs.beltMotorRps = rollerMotor.getEncoder().getVelocity() / 60.0;
        inputs.beltMotorSupplyCurrent = rollerMotor.getOutputCurrent();

        inputs.pivotMotorConnected = BaseStatusSignal.isAllGood(pivotMotorVoltageSig);
        inputs.pivotMotorConfigured = pivotMotorConfigured;
        inputs.pivotMotorVoltage = pivotMotorVoltageSig.getValueAsDouble();
        inputs.pivotMotorRps = pivotMotorVelocitySig.getValueAsDouble();
        inputs.pivotMotorSupplyCurrent = pivotMotorCurrentSig.getValueAsDouble();
        inputs.pivotMotorPosition = pivotMotorPositionSig.getValueAsDouble();
    }

    @Override
    public void applyOutputs(BeltBedIOOutputs outputs) {
        switch (outputs.beltMode) {
            case OFF:
                rollerMotor.stopMotor();
                slewRate.reset(0.0);
                break;
            case VOLTAGE:
                rollerMotor.setVoltage((slewRate.calculate(outputs.beltVoltageSetpoint, 4.2, 1000000)));
                break;
            default:
                break;
        }
        switch (outputs.pivotMode) {
            case OFF:
                pivotMotor.stopMotor();
                break;
            case POSITION:
                pivotMotor.setControl(pivotPosition.withPosition(outputs.pivotPositionSetpoint).withEnableFOC(false));
                // pivotMotor.setControl(pivotPosition.withPosition(outputs.pivotPositionSetpoint).withEnableFOC(false));
                break;
            case VOLTAGE:
                pivotMotor.setVoltage(outputs.pivotVoltage);
            case AUTO:
                double diffAllowedPos = 0.05;
                double leftPos = RobotState.getInstance().leftintakePos(); //Left intake feedback
                double rightPos = RobotState.getInstance().rightintakePos(); //Right intake feedback
                double maxIntakePos = IntakeConstants.forwardSoftLimit; //Most Inward
                double higherIntakePos = Math.max(leftPos, rightPos); //More Inward
                double lowerIntakePos = Math.min(leftPos, rightPos); //More Outward
                double maxPivotPos = BeltBedConstants.forwardSoftLimit; // Most Upward
                double pos = ((maxPivotPos / maxIntakePos)
                        * Math.max(Math.min(higherIntakePos, (lowerIntakePos + diffAllowedPos)), 0));
                pivotMotor.setControl(pivotPosition.withPosition(pos));
            default:
                break;
        }
    }
}
