package ramtech.os2026.subsystems.shooter.flywheel;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import ramtech.os2026.subsystems.shooter.ShotCalculator;

/**
 * Physics sim implementation of flywheel IO.
 *
 * <p>
 * Four NEOs on SparkMaxes driving one flywheel shaft. Left A is the leader, Left B follows it, and both right motors
 * follow it inverted. Modeled as a single FlywheelSim with a four motor gearbox; each motor reports a quarter of the
 * total current draw. The SparkMax velocity loop is approximated with a kV feedforward plus a P term.
 *
 * <p>
 * Velocities are in flywheel rotations per second, positive shoots. The right motors spin opposite the left, so they
 * report negated voltage and velocity.
 */
public class FlywheelIOSim implements FlywheelIO {
    // Flywheel physics
    private static final DCMotor flywheelGearbox = DCMotor.getNEO(4);
    private static final double flywheelReduction = 1.0; // TODO: Set actual reduction (motor rotations per wheel rotation)
    private static final double flywheelMoiKgM2 = 0.004; // TODO: Estimate from CAD

    // Velocity sim controller (rps), stands in for the SparkMax closed loop gains
    private static final double flywheelSimP = 0.3; // Volts per rps of error
    private static final double flywheelSimKv = 1.0
            / (flywheelGearbox.KvRadPerSecPerVolt / flywheelReduction / (2.0 * Math.PI)); // Volts per rps

    private static final double nominalVoltage = 12.0;

    // Physics
    private final FlywheelSim flywheelSim = new FlywheelSim(
            LinearSystemId.createFlywheelSystem(flywheelGearbox, flywheelMoiKgM2, flywheelReduction), flywheelGearbox);

    private double flywheelAppliedVolts = 0.0;

    @Override
    public void updateInputs(FlywheelIOInputs inputs) {
        // Step physics with the voltage chosen last loop
        flywheelSim.setInputVoltage(flywheelAppliedVolts);
        flywheelSim.update(0.02);

        double rps = getVelocityRps();
        // Load is shared evenly between the four motors
        double perMotorSupplyCurrent = supplyCurrent(flywheelSim.getCurrentDrawAmps(), flywheelAppliedVolts) / 4.0;

        inputs.leftAMotorConnected = true;
        inputs.leftAMotorConfigured = true;
        inputs.leftAMotorVoltage = flywheelAppliedVolts;
        inputs.leftAMotorRps = rps;
        inputs.leftAMotorSupplyCurrent = perMotorSupplyCurrent;

        // Follower, same direction as the leader
        inputs.leftBMotorConnected = true;
        inputs.leftBMotorConfigured = true;
        inputs.leftBMotorVoltage = flywheelAppliedVolts;
        inputs.leftBMotorRps = rps;
        inputs.leftBMotorSupplyCurrent = perMotorSupplyCurrent;

        // Inverted followers
        inputs.rightAMotorConnected = true;
        inputs.rightAMotorConfigured = true;
        inputs.rightAMotorVoltage = -flywheelAppliedVolts;
        inputs.rightAMotorRps = -rps;
        inputs.rightAMotorSupplyCurrent = perMotorSupplyCurrent;

        inputs.rightBMotorConnected = true;
        inputs.rightBMotorConfigured = true;
        inputs.rightBMotorVoltage = -flywheelAppliedVolts;
        inputs.rightBMotorRps = -rps;
        inputs.rightBMotorSupplyCurrent = perMotorSupplyCurrent;
    }

    @Override
    public void applyOutputs(FlywheelIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                flywheelAppliedVolts = 0.0;
                break;
            case VELOCITY:
                flywheelAppliedVolts = calculateVelocityVolts(outputs.flywheelVelocitySetpoint);
                break;
            case CALCULATED:
                flywheelAppliedVolts = calculateVelocityVolts(
                        ShotCalculator.getInstance().getLatest().flyWheelVelocity());
                break;
            default:
                break;
        }
    }

    private double getVelocityRps() {
        return Units.radiansToRotations(flywheelSim.getAngularVelocityRadPerSec());
    }

    private double calculateVelocityVolts(double setpointRps) {
        double feedback = flywheelSimP * (setpointRps - getVelocityRps());
        double feedforward = flywheelSimKv * setpointRps;
        return clampVolts(feedback + feedforward);
    }

    private static double clampVolts(double volts) {
        return MathUtil.clamp(volts, -nominalVoltage, nominalVoltage);
    }

    /** Approximates supply current from stator current and duty cycle. */
    private static double supplyCurrent(double statorCurrent, double appliedVolts) {
        return Math.abs(statorCurrent * appliedVolts / nominalVoltage);
    }
}
