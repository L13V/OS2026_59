package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Constants.VelocityControlConfig;
import frc.robot.util.MotorIO;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class IntakeRollersTest {
  private static final VelocityControlConfig CONFIG =
      new VelocityControlConfig(0.1, 0, 0, 0, 0.12, 0, false, 40, 60, 6000);
  private final FakeMotorIO left = new FakeMotorIO();
  private final FakeMotorIO right = new FakeMotorIO();

  @BeforeAll
  static void initializeHal() {
    HAL.initialize(500, 0);
  }

  @BeforeEach
  void enable() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  @AfterEach
  void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  private IntakeRollers rollers(double idleRpm, double intakeRpm) {
    return new IntakeRollers(left, right, CONFIG, CONFIG, idleRpm, intakeRpm);
  }

  @Test
  void startsAtIdleAndReturnsToIdleAfterButtonRelease() {
    var rollers = rollers(500, 2500);
    rollers.periodic();
    assertEquals(500, left.targetRpm);
    assertEquals(500, right.targetRpm);
    rollers.requestIntakeSpeed(true);
    rollers.periodic();
    assertEquals(2500, left.targetRpm);
    assertEquals(2500, right.targetRpm);
    rollers.requestIntakeSpeed(false);
    rollers.periodic();
    assertEquals(500, left.targetRpm);
    assertEquals(500, right.targetRpm);
  }

  @Test
  void disabledRobotStopsEvenWhenIntakeButtonIsHeld() {
    var rollers = rollers(500, 2500);
    rollers.requestIntakeSpeed(true);
    rollers.periodic();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    rollers.periodic();
    assertEquals(0, left.targetRpm);
    assertEquals(0, right.targetRpm);
  }

  @Test
  void lossOfEitherControllerStopsBothRollers() {
    var rollers = rollers(500, 2500);
    rollers.periodic();
    right.connected = false;
    rollers.periodic();
    assertEquals(0, left.targetRpm);
    assertEquals(0, right.targetRpm);
  }

  @Test
  void missingOrOutOfRangeSpeedsCannotRunEvenTheIdleMode() {
    var rollers = rollers(500, Double.NaN);
    rollers.periodic();
    assertEquals(0, left.targetRpm);
    rollers = rollers(500, 7000);
    rollers.periodic();
    assertEquals(0, left.targetRpm);
    assertEquals(0, right.targetRpm);
  }

  @Test
  void explicitStopPersistsUntilANewSpeedRequest() {
    var rollers = rollers(500, 2500);
    rollers.periodic();
    rollers.stop();
    rollers.periodic();
    assertEquals(0, left.targetRpm);
    rollers.requestIntakeSpeed(false);
    rollers.periodic();
    assertEquals(500, left.targetRpm);
  }

  private static class FakeMotorIO implements MotorIO {
    double targetRpm;
    boolean connected = true;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = connected;
      inputs.velocityControlConfigured = true;
    }

    @Override
    public void setVelocityRpm(double rpm) {
      targetRpm = rpm;
    }

    @Override
    public void stop() {
      targetRpm = 0;
    }
  }
}
