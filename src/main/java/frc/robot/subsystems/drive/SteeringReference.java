package frc.robot.subsystems.drive;

import java.util.function.DoublePredicate;

/** Acquires an absolute steering reference while disabled and invalidates it on feedback loss. */
final class SteeringReference {
  private boolean synchronizedToAbsolute;

  boolean update(
      boolean disabled,
      boolean feedbackHealthy,
      boolean controllerReset,
      double absoluteRadians,
      DoublePredicate synchronizeEncoder) {
    boolean valid = feedbackHealthy && Double.isFinite(absoluteRadians);
    if (!valid || controllerReset) synchronizedToAbsolute = false;
    if (!synchronizedToAbsolute && disabled && valid) {
      synchronizedToAbsolute = synchronizeEncoder.test(absoluteRadians);
    }
    return synchronizedToAbsolute;
  }
}
