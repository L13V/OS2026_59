package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.Constants.VoltageControlConfig;
import frc.robot.util.MotorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class IntakeRollersTest {
  private static final VoltageControlConfig CONFIG = new VoltageControlConfig(false, 30, 70, 13);
  private final FakeMotorIO left = new FakeMotorIO();
  private final FakeMotorIO right = new FakeMotorIO();

  @BeforeAll
  static void initializeHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void enable() {
    SimHooks.pauseTiming();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    SimHooks.resumeTiming();
  }

  private IntakeRollers rollers(double idleVolts, double intakeVolts) {
    return new IntakeRollers(
        left, right, CONFIG, CONFIG, idleVolts, intakeVolts, 6, -13, 10, 100_000_000, 0.1);
  }

  private void settle(IntakeRollers rollers) {
    for (int i = 0; i < 150; i++) {
      SimHooks.stepTiming(0.02);
      rollers.periodic();
    }
  }

  @Test
  void startsAtIdleAndReturnsToIdleAfterButtonRelease() {
    var rollers = rollers(6, 13);
    settle(rollers);
    assertEquals(6, left.targetVolts);
    assertEquals(6, right.targetVolts);
    rollers.requestIntakeSpeed(true);
    settle(rollers);
    assertEquals(13, left.targetVolts);
    assertEquals(13, right.targetVolts);
    rollers.requestIntakeSpeed(false);
    settle(rollers);
    assertEquals(6, left.targetVolts);
    assertEquals(6, right.targetVolts);
  }

  @Test
  void disabledRobotStopsEvenWhenIntakeButtonIsHeld() {
    var rollers = rollers(6, 13);
    rollers.requestIntakeSpeed(true);
    settle(rollers);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    rollers.periodic();
    assertEquals(0, left.targetVolts);
    assertEquals(0, right.targetVolts);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    SimHooks.stepTiming(0.02);
    rollers.periodic();
    assertEquals(0.2, left.targetVolts, 1e-6);
  }

  @Test
  void lossOfEitherControllerStopsBothRollers() {
    var rollers = rollers(6, 13);
    settle(rollers);
    int leftWrites = left.voltageWrites;
    right.connected = false;
    rollers.periodic();
    assertEquals(0, left.targetVolts);
    assertEquals(0, right.targetVolts);
    assertEquals(leftWrites, left.voltageWrites, "No transient output to the healthy side.");
  }

  @Test
  void missingOrOutOfRangeSpeedsCannotRunEvenTheIdleMode() {
    var rollers = rollers(6, Double.NaN);
    rollers.periodic();
    assertEquals(0, left.targetVolts);
    rollers = rollers(6, 14);
    rollers.periodic();
    assertEquals(0, left.targetVolts);
    assertEquals(0, right.targetVolts);
  }

  @Test
  void explicitStopPersistsUntilANewSpeedRequest() {
    var rollers = rollers(6, 13);
    settle(rollers);
    rollers.stop();
    rollers.periodic();
    assertEquals(0, left.targetVolts);
    rollers.setShooting(false);
    settle(rollers);
    assertEquals(0, left.targetVolts);
    rollers.requestIntakeSpeed(false);
    settle(rollers);
    assertEquals(6, left.targetVolts);
  }

  @Test
  void shootingOverridesIntakeAndReleasingItRestoresTheHeldButton() {
    var rollers = rollers(6, 13);
    rollers.requestIntakeSpeed(true);
    settle(rollers);
    rollers.setShooting(true);
    settle(rollers);
    assertEquals(6, left.targetVolts);
    assertEquals(6, right.targetVolts);
    rollers.setShooting(false);
    settle(rollers);
    assertEquals(13, left.targetVolts);
  }

  @Test
  void reverseHasPriorityAndReleaseRestoresTheCurrentRequest() {
    var rollers = rollers(6, 13);
    rollers.setShooting(true);
    settle(rollers);
    rollers.requestReverse(true);
    settle(rollers);
    assertEquals(-13, left.targetVolts);
    assertEquals(-13, right.targetVolts);
    rollers.requestReverse(false);
    settle(rollers);
    assertEquals(6, left.targetVolts);
  }

  @Test
  void bothMotorsShareTheSameVoltageRamp() {
    var rollers = rollers(6, 13);
    SimHooks.stepTiming(0.02);
    rollers.periodic();
    assertEquals(0.2, left.targetVolts, 1e-6);
    assertEquals(left.targetVolts, right.targetVolts);
    SimHooks.stepTiming(0.02);
    rollers.periodic();
    assertEquals(0.4, left.targetVolts, 1e-6);
  }

  @Test
  void releaseUsesTheOldFastRampDownInsteadOfTheAccelerationRate() {
    var rollers = rollers(6, 13);
    rollers.requestIntakeSpeed(true);
    settle(rollers);
    assertEquals(13, left.targetVolts);
    rollers.requestIntakeSpeed(false);
    SimHooks.stepTiming(0.02);
    rollers.periodic();
    assertEquals(6, left.targetVolts);
    assertEquals(6, right.targetVolts);
  }

  @Test
  void aLongLoopPauseCannotJumpStraightToFullVoltage() {
    var rollers = rollers(6, 13);
    rollers.requestIntakeSpeed(true);
    SimHooks.stepTiming(3.0);
    rollers.periodic();
    assertEquals(1, left.targetVolts, 1e-6);
    assertEquals(1, right.targetVolts, 1e-6);
  }

  @Test
  void configurationFailureStopsBothEvenWithValidVoltageRequests() {
    var rollers = rollers(6, 13);
    right.configured = false;
    settle(rollers);
    assertEquals(0, left.targetVolts);
    assertEquals(0, right.targetVolts);
    assertEquals(0, left.voltageWrites);
  }

  private static class FakeMotorIO implements MotorIO {
    double targetVolts;
    int voltageWrites;
    boolean connected = true;
    boolean configured = true;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = connected;
      inputs.voltageControlConfigured = configured;
    }

    @Override
    public void setVoltage(double volts) {
      targetVolts = volts;
      voltageWrites++;
    }

    @Override
    public void stop() {
      targetVolts = 0;
    }
  }
}
