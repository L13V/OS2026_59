package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import frc.robot.subsystems.intake.ShootingIntakeMotion.Config;
import frc.robot.subsystems.intake.ShootingIntakeMotion.Feedback;
import frc.robot.subsystems.intake.ShootingIntakeMotion.State;
import org.junit.jupiter.api.Test;

class ShootingIntakeMotionTest {
  // Different travel/signs demonstrate independent encoder calibration.
  private static final Config CONFIG = new Config(0, 10, 0, -20, 0, 8, 4, 0.2, 3);

  private static Feedback feedback(double left, double right, double bed) {
    return new Feedback(left, right, bed, false, false);
  }

  @Test
  void closesGraduallyWithSeparateTargetsAndClampsAfterTheDuration() {
    var motion = new ShootingIntakeMotion(CONFIG);
    var start = motion.update(true, 0, feedback(10, -20, 0)).orElseThrow();
    assertEquals(10, start.leftRotations());
    assertEquals(-20, start.rightRotations());
    var halfway = motion.update(true, 2, feedback(8, -16, 0)).orElseThrow();
    assertEquals(5, halfway.leftRotations(), 1e-9);
    assertEquals(-10, halfway.rightRotations(), 1e-9);
    var finalTarget = motion.update(true, 5, feedback(1, -2, 6)).orElseThrow();
    assertEquals(0, finalTarget.leftRotations());
    assertEquals(0, finalTarget.rightRotations());
  }

  @Test
  void linkedBedReachesItsEndpointWhenIntakeIsWithinTolerance() {
    var motion = new ShootingIntakeMotion(CONFIG);
    motion.update(true, 0, feedback(10, -20, 0));
    var almostClosed = new Feedback(0.05, -0.1, 7.5, false, false, true, false);
    motion.update(true, 4, almostClosed);
    var target = motion.update(true, 4.3, almostClosed).orElseThrow();
    assertEquals(8.0, target.bedRotations());
  }

  @Test
  void startsFromMeasuredPositionsWhenShootingBeginsMidTravel() {
    var motion = new ShootingIntakeMotion(CONFIG);
    var start = motion.update(true, 10, feedback(6, -8, 2)).orElseThrow();
    assertEquals(6, start.leftRotations());
    assertEquals(-8, start.rightRotations());
    var halfway = motion.update(true, 12, feedback(4, -6, 2)).orElseThrow();
    assertEquals(3, halfway.leftRotations(), 1e-9);
    assertEquals(-4, halfway.rightRotations(), 1e-9);
  }

  @Test
  void bedWaitsForTheDelayAndCannotRaiseAheadOfAStalledSide() {
    var motion = new ShootingIntakeMotion(CONFIG);
    motion.update(true, 0, feedback(10, -20, 0));
    var first = motion.update(true, 1, feedback(5, -16, 0)).orElseThrow();
    assertEquals(0, first.bedRotations());
    var delayed = motion.update(true, 1.3, feedback(3, -16, 0)).orElseThrow();
    assertEquals(1.6, delayed.bedRotations(), 1e-9);
    var stalled = motion.update(true, 2, feedback(0, -16, 1.6)).orElseThrow();
    assertEquals(1.6, stalled.bedRotations(), 1e-9);
  }

  @Test
  void stoppingShootingExtendsAndBedFollowsTheLessExtendedSide() {
    var motion = new ShootingIntakeMotion(CONFIG);
    motion.update(true, 0, feedback(10, -20, 0));
    motion.update(true, 4, new Feedback(0, 0, 8, true, false));
    assertEquals(State.HOLDING_CLOSED, motion.getState());
    var opening = motion.update(false, 5, feedback(0, 0, 8)).orElseThrow();
    assertEquals(10, opening.leftRotations());
    assertEquals(-20, opening.rightRotations());
    assertEquals(8, opening.bedRotations());
    motion.update(false, 6, feedback(10, -10, 8));
    var delayed = motion.update(false, 6.3, feedback(10, -10, 8)).orElseThrow();
    assertEquals(4, delayed.bedRotations(), 1e-9);
    motion.update(false, 7, new Feedback(10, -20, 0, false, true));
    assertEquals(State.IDLE, motion.getState());
    assertTrue(motion.update(false, 7.1, feedback(10, -20, 0)).isEmpty());
  }

  @Test
  void shortShotStillExtendsAndNewShotUsesTheCurrentMeasuredPosition() {
    var motion = new ShootingIntakeMotion(CONFIG);
    motion.update(true, 0, feedback(10, -20, 0));
    var out = motion.update(false, 1, feedback(8, -16, 1)).orElseThrow();
    assertEquals(10, out.leftRotations());
    var newShot = motion.update(true, 1.1, feedback(9, -18, 1)).orElseThrow();
    assertEquals(9, newShot.leftRotations());
    assertEquals(-18, newShot.rightRotations());
  }

  @Test
  void stalledMovesLatchFaultUntilExplicitlyCancelled() {
    var motion = new ShootingIntakeMotion(CONFIG);
    motion.update(true, 0, feedback(10, -20, 0));
    assertTrue(motion.update(true, 8, feedback(10, -20, 0)).isEmpty());
    assertEquals(State.FAULT, motion.getState());
    assertTrue(motion.update(false, 8.1, feedback(10, -20, 0)).isEmpty());
    motion.cancel();
    assertEquals(State.IDLE, motion.getState());
    assertTrue(motion.update(false, 9, feedback(10, -20, 0)).isEmpty());
  }

  @Test
  void neverMovesWithoutShootingAndRejectsMissingCalibrationOrFeedback() {
    var motion = new ShootingIntakeMotion(CONFIG);
    assertTrue(motion.update(false, 0, feedback(10, -20, 0)).isEmpty());
    assertTrue(motion.update(true, 1, feedback(Double.NaN, -20, 0)).isEmpty());
    assertEquals(State.FAULT, motion.getState());
    motion = new ShootingIntakeMotion(new Config(0, Double.NaN, 0, -20, 0, 8, 4, 0.2, 3));
    assertTrue(motion.update(true, 0, feedback(10, -20, 0)).isEmpty());
    assertEquals(State.FAULT, motion.getState());
  }
}
