package ramtech.os2026.subsystems.intake;

import static ramtech.os2026.util.PhoenixUtil.tryUntilOkWithStatus;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import ramtech.os2026.Constants.IntakeConstants;
import ramtech.os2026.util.DynamicRateLimiter;
import ramtech.os2026.util.SparkUtil;

public class IntakeIOReal implements IntakeIO {
    // Motors
    private final TalonFX leftRollerMotor = new TalonFX(IntakeConstants.leftRollerMotorID);
    private final TalonFX rightRollerMotor = new TalonFX(IntakeConstants.rightRollerMotorID);
    private final DynamicRateLimiter slewRate = new DynamicRateLimiter(0);

    private final SparkMax leftDeployMotor = new SparkMax(IntakeConstants.deployLeftID, MotorType.kBrushless);
    private final SparkMax rightDeployMotor = new SparkMax(IntakeConstants.deployRightID, MotorType.kBrushless);

    // Configuration
    // Rollers
    private final TalonFXConfiguration leftRollerMotorConfig = IntakeConstants.rollerMotorConfig;
    private boolean leftRollerMotorConfigured = false;

    private final TalonFXConfiguration rightRollerMotorConfig = IntakeConstants.rollerMotorConfig;
    private boolean rightRollerMotorConfigured = false;

    // Deploy
    private final SparkMaxConfig leftDeployMotorConfig = IntakeConstants.deployLeftConfig;
    private boolean leftDeployMotorConfigured = false;

    private final SparkMaxConfig rightDeployMotorConfig = IntakeConstants.deployRightConfig;
    private boolean rightDeployMotorConfigured = false;

    // Status Signals
    private final StatusSignal<Voltage> leftRollerMotorVoltageSig;
    private final StatusSignal<AngularVelocity> leftRollerMotorVelocitySig;
    private final StatusSignal<Current> leftRollerMotorCurrentSig;
    private final StatusSignal<Angle> leftRollerMotorPositionSig;

    private final StatusSignal<Voltage> rightRollerMotorVoltageSig;
    private final StatusSignal<AngularVelocity> rightRollerMotorVelocitySig;
    private final StatusSignal<Current> rightRollerMotorCurrentSig;
    private final StatusSignal<Angle> rightRollerMotorPositionSig;

    // Control Methods
    private final VoltageOut rollerVoltage = new VoltageOut(0.0);
    private final Follower rightFollower = new Follower(IntakeConstants.leftRollerMotorID, MotorAlignmentValue.Opposed);

    public IntakeIOReal() {

        // Configure Motors
        leftDeployMotorConfigured = SparkUtil.tryUntilOkWithStatus(leftDeployMotor, 5, () -> leftDeployMotor
                .configure(leftDeployMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

        rightDeployMotorConfigured = SparkUtil.tryUntilOkWithStatus(rightDeployMotor, 5, () -> rightDeployMotor
                .configure(rightDeployMotorConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters));

        leftRollerMotorConfigured = tryUntilOkWithStatus(5,
                () -> leftRollerMotor.getConfigurator().apply(leftRollerMotorConfig, 0.25));
        rightRollerMotorConfigured = tryUntilOkWithStatus(5,
                () -> rightRollerMotor.getConfigurator().apply(rightRollerMotorConfig, 0.25));

        leftRollerMotorVoltageSig = leftRollerMotor.getMotorVoltage();
        leftRollerMotorVelocitySig = leftRollerMotor.getVelocity();
        leftRollerMotorPositionSig = leftRollerMotor.getPosition();
        leftRollerMotorCurrentSig = leftRollerMotor.getSupplyCurrent();

        rightRollerMotorVoltageSig = rightRollerMotor.getMotorVoltage();
        rightRollerMotorVelocitySig = rightRollerMotor.getVelocity();
        rightRollerMotorPositionSig = rightRollerMotor.getPosition();
        rightRollerMotorCurrentSig = rightRollerMotor.getSupplyCurrent();

        BaseStatusSignal.setUpdateFrequencyForAll(50.0, leftRollerMotorVoltageSig, leftRollerMotorVelocitySig,
                leftRollerMotorPositionSig, leftRollerMotorCurrentSig, rightRollerMotorVoltageSig,
                rightRollerMotorVelocitySig, rightRollerMotorPositionSig, rightRollerMotorCurrentSig);

        leftRollerMotor.optimizeBusUtilization();
        rightRollerMotor.optimizeBusUtilization();
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        inputs.rollerSignalsOk = BaseStatusSignal.refreshAll(leftRollerMotorVoltageSig, leftRollerMotorVelocitySig,
                leftRollerMotorPositionSig, leftRollerMotorCurrentSig, rightRollerMotorVoltageSig,
                rightRollerMotorVelocitySig, rightRollerMotorPositionSig, rightRollerMotorCurrentSig);

        // Configuration
        inputs.leftDeployMotorConnected = leftDeployMotor.getBusVoltage() != 0.0;
        inputs.leftDeployMotorConfigured = leftDeployMotorConfigured;
        inputs.leftDeployMotorVoltage = leftDeployMotor.getBusVoltage() * leftDeployMotor.getAppliedOutput();
        inputs.leftDeployMotorRps = leftDeployMotor.getEncoder().getVelocity() / 60.0;
        inputs.leftDeployMotorSupplyCurrent = leftDeployMotor.getOutputCurrent();
        inputs.leftDeployMotorPosition = leftDeployMotor.getEncoder().getPosition();

        inputs.rightDeployMotorConnected = rightDeployMotor.getBusVoltage() != 0.0;
        inputs.rightDeployMotorConfigured = rightDeployMotorConfigured;
        inputs.rightDeployMotorVoltage = rightDeployMotor.getBusVoltage() * rightDeployMotor.getAppliedOutput();
        inputs.rightDeployMotorRps = rightDeployMotor.getEncoder().getVelocity() / 60.0;
        inputs.rightDeployMotorSupplyCurrent = rightDeployMotor.getOutputCurrent();
        inputs.rightDeployMotorPosition = rightDeployMotor.getEncoder().getPosition();

        inputs.leftRollerMotorConnected = BaseStatusSignal.isAllGood(leftRollerMotorVoltageSig);
        inputs.leftRollerMotorConfigured = leftRollerMotorConfigured;
        inputs.leftRollerMotorVoltage = leftRollerMotorVoltageSig.getValueAsDouble();
        inputs.leftRollerMotorRps = leftRollerMotorVelocitySig.getValueAsDouble();
        inputs.leftRollerMotorSupplyCurrent = leftRollerMotorCurrentSig.getValueAsDouble();

        inputs.rightRollerMotorConnected = BaseStatusSignal.isAllGood(rightRollerMotorVoltageSig);
        inputs.rightRollerMotorConfigured = rightRollerMotorConfigured;
        inputs.rightRollerMotorVoltage = rightRollerMotorVoltageSig.getValueAsDouble();
        inputs.rightRollerMotorRps = rightRollerMotorVelocitySig.getValueAsDouble();
        inputs.rightRollerMotorSupplyCurrent = rightRollerMotorCurrentSig.getValueAsDouble();
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.rollerMode) {
            case OFF:
                leftRollerMotor.stopMotor();
                rightRollerMotor.stopMotor();
                slewRate.reset(0);
                break;
            case VOLTAGE:
                leftRollerMotor.setControl(
                        rollerVoltage.withOutput(slewRate.calculate(outputs.rollerVoltageSetpoint, 60, 1000000)));
                rightRollerMotor.setControl(rightFollower);
                break;
            default:
                break;
        }
        switch (outputs.deployMode) {
            case OFF:
                leftDeployMotor.stopMotor();
                rightDeployMotor.stopMotor();
                break;
            case POSITION:
                leftDeployMotor.getClosedLoopController().setSetpoint(outputs.deployPositionSetpoint,
                        ControlType.kPosition);
                rightDeployMotor.getClosedLoopController().setSetpoint(outputs.deployPositionSetpoint,
                        ControlType.kPosition);
                break;
            case OSCILLATE:
                // double oscPos = Math.cos(((1 / IntakeConstants.cosMultiplier) * outputs.cosTimeSeconds * Math.PI) + 1);

                // double oscPos =
                // double oscPos = outputs.cosTimeSeconds*(1/IntakeConstants.cosMultiplier);

                double oscPos = MathUtil.clamp(
                        (1 / IntakeConstants.cosMultiplier) * outputs.cosTimeSeconds
                                * (IntakeConstants.forwardSoftLimit - IntakeConstants.reverseSoftLimit),
                        IntakeConstants.reverseSoftLimit, IntakeConstants.forwardSoftLimit);
                leftDeployMotor.getClosedLoopController().setSetpoint(oscPos, ControlType.kPosition);
                rightDeployMotor.getClosedLoopController().setSetpoint(oscPos, ControlType.kPosition);
                break;
            default:
                break;
        }
    }
}
