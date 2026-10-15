package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import java.util.concurrent.locks.ReentrantLock;
import org.junit.jupiter.api.Test;

class DriveTest {
  @Test
  void releasesOdometryLockWhenAnInputUpdateThrows() {
    HAL.initialize(500, 0);
    var expected = new IllegalStateException("Simulated gyro read failure");
    var gyro =
        new GyroIO() {
          @Override
          public void updateInputs(GyroIOInputs inputs) {
            throw expected;
          }
        };
    var drive =
        new Drive(gyro, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {});
    try {
      assertSame(expected, assertThrows(IllegalStateException.class, drive::periodic));
      assertFalse(((ReentrantLock) Drive.odometryLock).isLocked());
    } finally {
      CommandScheduler.getInstance().unregisterSubsystem(drive);
    }
  }
}
