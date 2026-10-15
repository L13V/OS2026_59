package frc.robot.util;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Constants.PositionControlConfig;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

class PositionMotorTest {
  private static final PositionControlConfig CONFIG =
      new PositionControlConfig(0.2, 0.0, 0.0, false, 20, 0.2, 0.0, 10.0, 0.1, 1.0);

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

  @Test
  void independentAxesKeepSeparateTargetsAndCheckMeasuredVelocity() {
    var leftIO = new FakeMotorIO();
    var rightIO = new FakeMotorIO();
    var left = new PositionMotor("Test/Left", leftIO, CONFIG);
    var right = new PositionMotor("Test/Right", rightIO, CONFIG);
    left.periodic();
    right.periodic();
    assertTrue(left.setPosition(4.0));
    assertTrue(right.setPosition(6.0));
    left.periodic();
    right.periodic();
    assertEquals(4.0, leftIO.target);
    assertEquals(6.0, rightIO.target);
    leftIO.position = 4.0;
    leftIO.velocity = 2.0;
    left.periodic();
    assertFalse(left.atTarget());
    leftIO.velocity = 0.0;
    left.periodic();
    assertTrue(left.atTarget());
    assertFalse(right.atTarget());
  }

  @Test
  void referenceLossStopsAndClearsTheTarget() {
    var io = new FakeMotorIO();
    var motor = new PositionMotor("Test/LostReference", io, CONFIG);
    motor.periodic();
    assertTrue(motor.setPosition(4.0));
    motor.periodic();
    io.referenced = false;
    motor.periodic();
    assertTrue(Double.isNaN(io.target));
    assertFalse(motor.isReady());
    io.referenced = true;
    motor.periodic();
    assertTrue(Double.isNaN(io.target));
  }

  @Test
  void flashedControllerAcceptsGoalsWithoutCodePid() {
    var io = new FakeMotorIO();
    var motor = new PositionMotor("Test/Flashed", io, PositionControlConfig.flashed(0.25, 15.0));
    motor.periodic();
    assertTrue(motor.setPosition(12.0));
    motor.periodic();
    assertEquals(12.0, io.target);
    assertFalse(motor.atTarget());
    io.position = 12.0;
    io.velocity = 0.0;
    motor.periodic();
    assertTrue(motor.atTarget());
  }

  @Test
  void rejectsInvalidTargetsAndUnconfiguredAxes() {
    var io = new FakeMotorIO();
    var motor = new PositionMotor("Test/Bounds", io, CONFIG);
    motor.periodic();
    assertFalse(motor.setPosition(Double.NaN));
    assertFalse(motor.setPosition(11.0));
    assertFalse(motor.setPosition(-1.0));
    var unconfigured =
        new PositionMotor("Test/Unconfigured", io, PositionControlConfig.unconfigured());
    unconfigured.periodic();
    assertFalse(unconfigured.setPosition(0.0));
  }

  @Test
  void referencingRequiresDisabledAndDisableClearsTargets() {
    var io = new FakeMotorIO();
    var motor = new PositionMotor("Test/Disable", io, CONFIG);
    motor.periodic();
    assertFalse(motor.establishReference(0.0));
    assertTrue(motor.setPosition(4.0));
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    motor.periodic();
    assertTrue(Double.isNaN(io.target));
    assertTrue(motor.establishReference(0.0));
    assertEquals(1, io.referenceCalls);
  }

  private static class FakeMotorIO implements MotorIO {
    double target = Double.NaN;
    double position;
    double velocity;
    boolean referenced = true;
    int referenceCalls;

    @Override
    public void updateInputs(MotorIOInputs inputs) {
      inputs.connected = true;
      inputs.positionControlConfigured = true;
      inputs.positionReferenced = referenced;
      inputs.positionRotations = position;
      inputs.velocityRpm = velocity;
    }

    @Override
    public void setPositionRotations(double rotations) {
      target = rotations;
    }

    @Override
    public void stop() {
      target = Double.NaN;
    }

    @Override
    public boolean setPositionReference(double rotations) {
      referenceCalls++;
      return true;
    }
  }
}
