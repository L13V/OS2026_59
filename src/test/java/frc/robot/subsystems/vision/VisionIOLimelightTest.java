package frc.robot.subsystems.vision;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class VisionIOLimelightTest {
  private static double[] packet() {
    return new double[] {2.0, 3.0, 0.0, 0.0, 0.0, 90.0, 50.0, 2.0, 1.0, 3.0, 0.5};
  }

  @Test
  void subtractsLatencyFromServerTimestampAndConvertsDegrees() {
    var sample = VisionIOLimelight.parseObservation(10_000_000, packet());
    assertNotNull(sample);
    assertEquals(9.95, sample.timestampSeconds(), 1.0e-9);
    assertEquals(2.0, sample.pose().getX());
    assertEquals(3.0, sample.pose().getY());
    assertEquals(Math.PI / 2.0, sample.pose().getRotation().getZ(), 1.0e-9);
    assertEquals(2, sample.tagCount());
    assertEquals(3.0, sample.averageTagDistanceMeters());
  }

  @Test
  void ignoresIncompletePacketsAndMissingPublishTimes() {
    assertNull(VisionIOLimelight.parseObservation(10_000_000, new double[0]));
    assertNull(VisionIOLimelight.parseObservation(10_000_000, new double[7]));
    assertNull(VisionIOLimelight.parseObservation(0, packet()));
  }

  @Test
  void ignoresInvalidPacketValues() {
    for (int index = 0; index < 11; index++) {
      var values = packet();
      values[index] = Double.NaN;
      assertNull(VisionIOLimelight.parseObservation(10_000_000, values));
    }
    for (int index : new int[] {6, 7, 9}) {
      var values = packet();
      values[index] = -1.0;
      assertNull(VisionIOLimelight.parseObservation(10_000_000, values));
    }
    var values = packet();
    values[7] = 1.5;
    assertNull(VisionIOLimelight.parseObservation(10_000_000, values));
  }
}
