package frc.robot.util;

import static frc.robot.util.SparkUtil.ifOk;

import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.PositionControlConfig;
import java.util.function.DoubleSupplier;

/**
 * Spark Max IO. Position PID, inversion, current limit, and soft limits are flashed on the
 * controller. This class only reads the encoder and sends a position goal.
 */
public class MotorIOSparkMax implements MotorIO {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final PositionControlConfig positionConfig;
  private final boolean positionConfigured;
  private boolean positionReferenced = false;

  public MotorIOSparkMax(int canId) {
    this(canId, PositionControlConfig.unconfigured());
  }

  public MotorIOSparkMax(int canId, PositionControlConfig positionConfig) {
    this.positionConfig = positionConfig;
    motor = new SparkMax(canId, MotorType.kBrushless);
    encoder = motor.getEncoder();
    motor.stopMotor();
    positionConfigured = positionConfig.isConfigured();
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
      // Slot 0 is the PID burned in REV Hardware Client.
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
