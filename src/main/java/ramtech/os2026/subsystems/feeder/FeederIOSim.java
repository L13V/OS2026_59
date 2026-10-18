package ramtech.os2026.subsystems.feeder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/**
 * Physics sim implementation of feeder IO.
 *
 * <p>
 * Two NEOs on SparkMaxes driving the same roller shaft, with the right motor following the left. Modeled as a single
 * DCMotorSim with a two motor gearbox; each motor reports half of the total current draw. The right motor follows
 * inverted, so it reports negated voltage and velocity.
 *
 * <p>
 * Velocities are reported in mechanism rotations per second, positive feeds toward the shooter.
 */
public class FeederIOSim implements FeederIO {
    // Roller physics
    private static final DCMotor feederGearbox = DCMotor.getNEO(2);
    private static final double feederReduction = 3.0; // TODO: Set actual reduction
    private static final double feederMoiKgM2 = 0.002; // TODO: Estimate from CAD

    private static final double nominalVoltage = 12.0;

    // Physics
    private final DCMotorSim feederSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(feederGearbox, feederMoiKgM2, feederReduction), feederGearbox);

    private double feederAppliedVolts = 0.0;

    @Override
    public void updateInputs(FeederIOInputs inputs) {
        // Step physics with the voltage chosen last loop
        feederSim.setInputVoltage(feederAppliedVolts);
        feederSim.update(0.02);

        double rps = feederSim.getAngularVelocityRPM() / 60.0;
        // Load is shared evenly between the two motors
        double perMotorSupplyCurrent = supplyCurrent(feederSim.getCurrentDrawAmps(), feederAppliedVolts) / 2.0;

        inputs.feederLeftMotorConnected = true;
        inputs.feederLeftMotorConfigured = true;
        inputs.feederLeftMotorVoltage = feederAppliedVolts;
        inputs.feederLeftMotorRps = rps;
        inputs.feederLeftMotorSupplyCurrent = perMotorSupplyCurrent;

        // Inverted follower, spins opposite the leader
        inputs.feederRightMotorConnected = true;
        inputs.feederRightMotorConfigured = true;
        inputs.feederRightMotorVoltage = -feederAppliedVolts;
        inputs.feederRightMotorRps = -rps;
        inputs.feederRightMotorSupplyCurrent = perMotorSupplyCurrent;
    }

    @Override
    public void applyOutputs(FeederIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                feederAppliedVolts = 0.0;
                break;
            case VOLTAGE:
                feederAppliedVolts = clampVolts(outputs.feederVoltageSetpoint);
                break;
            default:
                break;
        }
    }

    private static double clampVolts(double volts) {
        return MathUtil.clamp(volts, -nominalVoltage, nominalVoltage);
    }

    /** Approximates supply current from stator current and duty cycle. */
    private static double supplyCurrent(double statorCurrent, double appliedVolts) {
        return Math.abs(statorCurrent * appliedVolts / nominalVoltage);
    }
}
