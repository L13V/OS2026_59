package frc.robot.util;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.VelocityControlConfig;

/** One Kraken/Talon FX with its own rotor velocity feedback and voltage-based PID/feedforward. */
public class MotorIOTalonFX implements MotorIO {
  private final TalonFX motor;
  private final VelocityControlConfig config;
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0).withEnableFOC(false);
  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> voltage;
  private final StatusSignal<Current> current;
  private boolean configured;

  public MotorIOTalonFX(int canId, VelocityControlConfig config) {
    this.config = config;
    motor = new TalonFX(canId);
    motor.stopMotor();
    position = motor.getPosition();
    velocity = motor.getVelocity();
    voltage = motor.getMotorVoltage();
    current = motor.getStatorCurrent();
    if (config.isConfigured()) {
      var settings = new TalonFXConfiguration();
      settings.MotorOutput.Inverted =
          config.inverted()
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      settings.MotorOutput.NeutralMode = NeutralModeValue.Coast;
      settings.CurrentLimits.SupplyCurrentLimit = config.supplyCurrentLimitAmps();
      settings.CurrentLimits.SupplyCurrentLimitEnable = true;
      settings.CurrentLimits.StatorCurrentLimit = config.statorCurrentLimitAmps();
      settings.CurrentLimits.StatorCurrentLimitEnable = true;
      settings.Slot0.kP = config.kP();
      settings.Slot0.kI = config.kI();
      settings.Slot0.kD = config.kD();
      settings.Slot0.kS = config.kS();
      settings.Slot0.kV = config.kV();
      settings.Slot0.kA = config.kA();
      for (int attempt = 0; attempt < 5 && !configured; attempt++) {
        configured = motor.getConfigurator().apply(settings).isOK();
      }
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
