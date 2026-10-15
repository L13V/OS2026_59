package frc.robot.util;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.VelocityControlConfig;
import frc.robot.Constants.VoltageControlConfig;

/** One Kraken/Talon FX with current protection and either voltage or optional velocity control. */
public class MotorIOTalonFX implements MotorIO {
  private final TalonFX motor;
  private final VelocityControlConfig config;
  private final VoltageControlConfig voltageConfig;
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(false);
  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Current> current;
  private boolean configured;
  private boolean voltageConfigured;

  public MotorIOTalonFX(int canId, VelocityControlConfig config) {
    this(canId, config, null);
  }

  public MotorIOTalonFX(int canId, VoltageControlConfig config) {
    this(
        canId,
        VelocityControlConfig.unconfigured(
            config.supplyCurrentLimitAmps(), config.statorCurrentLimitAmps()),
        config);
  }

  private MotorIOTalonFX(
      int canId, VelocityControlConfig config, VoltageControlConfig voltageConfig) {
    this.config = config;
    this.voltageConfig = voltageConfig;
    motor = new TalonFX(canId);
    motor.stopMotor();
    position = motor.getPosition();
    velocity = motor.getVelocity();
    voltage = motor.getMotorVoltage();
    current = motor.getStatorCurrent();
    if (config.hasCurrentLimits() && (voltageConfig == null || voltageConfig.isConfigured())) {
      var settings = new TalonFXConfiguration();
      settings.MotorOutput.Inverted =
          (voltageConfig == null ? config.inverted() : voltageConfig.inverted())
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      settings.MotorOutput.NeutralMode = NeutralModeValue.Coast;
      settings.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimitAmps();
      settings.CurrentLimits.SupplyCurrentLimitEnable = true;
      settings.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimitAmps();
      settings.CurrentLimits.StatorCurrentLimitEnable = true;
      if (config.isConfigured()) {
        settings.Slot0.kP = config.kP();
        settings.Slot0.kI = config.kI();
        settings.Slot0.kD = config.kD();
        settings.Slot0.kS = config.kS();
        settings.Slot0.kV = config.kV();
        settings.Slot0.kA = config.kA();
      }
      boolean applied = false;
      for (int attempt = 0; attempt < 5 && !applied; attempt++) {
        applied = motor.getConfigurator().apply(settings).isOK();
      }
      // Applying current limits alone must not enable an untuned velocity loop.
      configured = applied && config.isConfigured();
      voltageConfigured = applied && voltageConfig != null && voltageConfig.isConfigured();
    }
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, velocity, voltage, current);
    motor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(position, velocity, voltage, current).isOK();
    inputs.positionRotations = position.getValueAsDouble();
    inputs.velocityRpm = velocity.getValueAsDouble() * 60.0;
    inputs.appliedVolts = voltage.getValueAsDouble();
    inputs.currentAmps = current.getValueAsDouble();
    inputs.velocityControlConfigured = configured;
    inputs.voltageControlConfigured = voltageConfigured;
  }

  @Override
  public void setVoltage(double volts) {
    if (DriverStation.isEnabled() && voltageConfigured && voltageConfig.contains(volts)) {
      motor.setControl(voltageRequest.withOutput(volts));
    } else {
      stop();
    }
  }

  @Override
  public void setVelocityRpm(double rpm) {
    if (configured && config.contains(rpm)) {
      motor.setControl(velocityRequest.withVelocity(rpm / 60.0));
    } else {
      stop();
    }
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
