package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;

/** Previous robot's ramp: separate rates for increasing and decreasing output magnitude. */
public final class DynamicRateLimiter {
  private final double maxStepSeconds;
  private double previousValue;
  private double previousTime;

  public DynamicRateLimiter(double initialValue, double maxStepSeconds) {
    this.maxStepSeconds = maxStepSeconds;
    reset(initialValue);
  }

  public double calculate(double input, double accelerationLimit, double decelerationLimit) {
    double now = Timer.getFPGATimestamp();
    double dt = MathUtil.clamp(now - previousTime, 0.0, maxStepSeconds);
    previousTime = now;
    double rate = Math.abs(input) > Math.abs(previousValue) ? accelerationLimit : decelerationLimit;
    previousValue += MathUtil.clamp(input - previousValue, -rate * dt, rate * dt);
    return previousValue;
  }

  public void reset(double value) {
    previousValue = value;
    previousTime = Timer.getFPGATimestamp();
  }
}
