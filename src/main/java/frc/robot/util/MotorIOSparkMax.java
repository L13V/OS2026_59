package frc.robot.util;

import static frc.robot.util.SparkUtil.ifOk;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.PositionControlConfig;
import java.util.function.DoubleSupplier;

/** Spark Max IO, with optional independent on-controller position control. */
public class MotorIOSparkMax implements MotorIO {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final PositionControlConfig positionConfig;
  private boolean positionConfigured = false;
  private boolean positionReferenced = false;

  public MotorIOSparkMax(int canId) {
    this(canId, PositionControlConfig.unconfigured());
  }

  public MotorIOSparkMax(int canId, PositionControlConfig positionConfig) {
    this.positionConfig = positionConfig;
    motor = new SparkMax(canId, MotorType.kBrushless);
    encoder = motor.getEncoder();
    motor.stopMotor();
    if (positionConfig.isConfigured()) {
      var config = new SparkMaxConfig();
      config
          .inverted(positionConfig.inverted())
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(positionConfig.currentLimitAmps())
          .voltageCompensation(12.0);
      config.encoder.positionConversionFactor(1.0).velocityConversionFactor(1.0);
      config
          .closedLoop
          .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
          .positionWrappingEnabled(false)
          .pid(positionConfig.kP(), positionConfig.kI(), positionConfig.kD())
          .outputRange(-positionConfig.maxOutput(), positionConfig.maxOutput());
      config
          .softLimit
          .forwardSoftLimit(positionConfig.maxRotations())
          .forwardSoftLimitEnabled(true)
          .reverseSoftLimit(positionConfig.minRotations())
          .reverseSoftLimitEnabled(true);
      config
          .signals
          .primaryEncoderPositionAlwaysOn(true)
          .primaryEncoderPositionPeriodMs(20)
          .primaryEncoderVelocityAlwaysOn(true)
          .primaryEncoderVelocityPeriodMs(20);
      for (int attempt = 0; attempt < 5 && !positionConfigured; attempt++) {
        positionConfigured =
            motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters)
                == REVLibError.kOk;
      }
    }
  }

  @Override
  public void updateInputs(MotorIOInputs inputs) {
    SparkUtil.sparkStickyFault = false;
    ifOk(motor, encoder::getPosition, value -> inputs.positionRotations = value);
    ifOk(motor, encoder::getVelocity, value -> inputs.velocityRpm = value);
    ifOk(
        motor,
        new DoubleSupplier[] {motor::getAppliedOutput, motor::getBusVoltage},
        values -> inputs.appliedVolts = values[0] * values[1]);
    ifOk(motor, motor::getOutputCurrent, value -> inputs.currentAmps = value);
    inputs.connected = connectedDebounce.calculate(!SparkUtil.sparkStickyFault);
    // Encoder position is lost after a controller reset or communication failure.
    if (positionConfigured) {
      boolean reset = motor.getStickyWarnings().hasReset;
      boolean warningReadOk = motor.getLastError() == REVLibError.kOk;
      if (SparkUtil.sparkStickyFault || !warningReadOk || reset) {
        positionReferenced = false;
        motor.stopMotor();
      }
    }
    inputs.positionControlConfigured = positionConfigured;
    inputs.positionReferenced = positionReferenced;
  }

  @Override
  public void setPositionRotations(double rotations) {
    if (positionConfigured && positionReferenced && positionConfig.contains(rotations)) {
      motor.getClosedLoopController().setSetpoint(rotations, ControlType.kPosition);
    } else {
      stop();
    }
  }

  @Override
  public boolean setPositionReference(double rotations) {
    stop();
    positionReferenced = false;
    if (!DriverStation.isDisabled() || !positionConfigured || !positionConfig.contains(rotations)) {
      return false;
    }
    positionReferenced =
        motor.clearFaults() == REVLibError.kOk && encoder.setPosition(rotations) == REVLibError.kOk;
    return positionReferenced;
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
