package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

class SteeringReferenceTest {
  @Test
  void startsUnreferencedAndNeverSynchronizesWhileEnabled() {
    var reference = new SteeringReference();
    var writes = new AtomicInteger();
    assertFalse(
        reference.update(
            false,
            true,
            false,
            1.2,
            radians -> {
              writes.incrementAndGet();
              return true;
            }));
    assertEquals(0, writes.get());
  }

  @Test
  void usesAbsoluteAngleOnceAndRetainsReferenceWhenEnabled() {
    var reference = new SteeringReference();
    assertTrue(
        reference.update(
            true,
            true,
            false,
            5.7,
            radians -> {
              assertEquals(5.7, radians);
              return true;
            }));
    assertTrue(
        reference.update(
            true,
            true,
            false,
            0.1,
            radians -> {
              fail("A valid reference must not be rewritten on each disabled cycle.");
              return false;
            }));
    assertTrue(reference.update(false, true, false, 0.1, radians -> false));
  }

  @Test
  void missingFeedbackOrInvalidAnglesCannotEstablishAReference() {
    var reference = new SteeringReference();
    assertFalse(reference.update(true, false, false, 1.2, radians -> true));
    assertFalse(reference.update(true, true, false, Double.NaN, radians -> true));
    assertFalse(reference.update(true, true, false, Double.POSITIVE_INFINITY, radians -> true));
  }

  @Test
  void failedEncoderWriteRetriesOnlyWhileDisabled() {
    var reference = new SteeringReference();
    assertFalse(reference.update(true, true, false, 1.2, radians -> false));
    assertFalse(reference.update(false, true, false, 1.2, radians -> true));
    assertTrue(reference.update(true, true, false, 1.2, radians -> true));
  }

  @Test
  void resetAndFeedbackLossRequireANewDisabledSynchronization() {
    var reference = new SteeringReference();
    assertTrue(reference.update(true, true, false, 1.2, radians -> true));
    assertFalse(reference.update(false, true, true, 1.2, radians -> true));
    assertFalse(reference.update(false, true, false, 1.2, radians -> true));
    assertTrue(reference.update(true, true, false, 2.3, radians -> true));
    assertFalse(reference.update(false, false, false, 2.3, radians -> true));
    assertFalse(reference.update(false, true, false, 2.3, radians -> true));
    assertTrue(reference.update(true, true, false, 2.3, radians -> true));
  }
}
