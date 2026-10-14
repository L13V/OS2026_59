package frc.robot.util;

import static frc.robot.util.SparkUtil.ifOk;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.filter.Debouncer;
import java.util.function.DoubleSupplier;

/** Spark Max IO for a brushless mechanism motor. No mechanism configuration is applied yet. */
public class MotorIOSparkMax implements MotorIO {
  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public MotorIOSparkMax(int canId) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    encoder = motor.getEncoder();
    motor.stopMotor();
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
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
