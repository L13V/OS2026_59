package ramtech.os2026.subsystems.shooter.hood;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * Physics sim implementation of hood IO.
 *
 * <p>
 * Two NEOs on SparkMaxes driving one hood pivot, with the right motor following the left. Modeled as a single
 * SingleJointedArmSim with a two motor gearbox; each motor reports half of the total current draw. The SparkMax
 * position loop is approximated with a PIDController plus physics derived gravity feedforward.
 *
 * <p>
 * All positions/velocities are reported in mechanism rotations (and rot/s). Position 0 is the lowered hardstop,
 * positive raises the hood. The right Spark is inverted, so both sides report the same values. NOTE: the real IO
 * currently has every conversion factor at 1.0 so it reports motor rotations; set them to match hoodReduction so real
 * and sim agree.
 */
public class HoodIOSim implements HoodIO {
    // Hood physics
    private static final int hoodMotorCount = 2;
    private static final DCMotor hoodGearbox = DCMotor.getNEO(hoodMotorCount);
    private static final double hoodReduction = 50.0; // TODO: Set actual reduction
    private static final double hoodArmLengthMeters = 0.2; // TODO: Pivot -> hood CoM * 2
    private static final double hoodArmMassKg = 1.5; // TODO: Estimate from CAD
    private static final double hoodLoweredAngleRad = Units.degreesToRadians(0.0);
    private static final double hoodMaxTravelRotations = Units.degreesToRotations(41.2122); // Matches ShotCalculator
    private static final boolean hoodSimulateGravity = true;

    // Hood sim controller (rotations), stands in for the SparkMax closed loop gains
    private static final double hoodSimP = 80.0; // Volts per rotation of error
    private static final double hoodSimD = 2.0;

    private static final double nominalVoltage = 12.0;

    // Physics
    private final SingleJointedArmSim hoodSim = new SingleJointedArmSim(hoodGearbox, hoodReduction,
            SingleJointedArmSim.estimateMOI(hoodArmLengthMeters, hoodArmMassKg), hoodArmLengthMeters,
            hoodLoweredAngleRad, hoodLoweredAngleRad + Units.rotationsToRadians(hoodMaxTravelRotations),
            hoodSimulateGravity, hoodLoweredAngleRad);

    // Control
    private final PIDController hoodController = new PIDController(hoodSimP, 0.0, hoodSimD);
    // Volts to hold the hood horizontal (scaled by cos(angle))
    private final double hoodKg;
    private boolean hoodClosedLoop = false;

    private double hoodAppliedVolts = 0.0;

    public HoodIOSim() {
        double holdTorqueNm = hoodArmMassKg * 9.81 * hoodArmLengthMeters / 2.0;
        hoodKg = hoodSimulateGravity ? hoodGearbox.getVoltage(holdTorqueNm / hoodReduction, 0.0) : 0.0;
    }

    @Override
    public void updateInputs(HoodIOInputs inputs) {
        // Step physics with the voltage chosen last loop
        hoodSim.setInputVoltage(hoodAppliedVolts);
        hoodSim.update(0.02);

        double position = getHoodPosition();
        double rps = Units.radiansToRotations(hoodSim.getVelocityRadPerSec());
        // Load is shared evenly between the two motors
        double perMotorSupplyCurrent = supplyCurrent(hoodSim.getCurrentDrawAmps(), hoodAppliedVolts) / hoodMotorCount;

        inputs.leftMotorConnected = true;
        inputs.leftMotorConfigured = true;
        inputs.leftMotorVoltage = hoodAppliedVolts;
        inputs.leftMotorRps = rps;
        inputs.leftMotorSupplyCurrent = perMotorSupplyCurrent;
        inputs.leftMotorPosition = position;

        inputs.rightMotorConnected = true;
        inputs.rightMotorConfigured = true;
        inputs.rightMotorVoltage = hoodAppliedVolts;
        inputs.rightMotorRps = rps;
        inputs.rightMotorSupplyCurrent = perMotorSupplyCurrent;
        inputs.rightMotorPosition = position;
    }

    @Override
    public void applyOutputs(HoodIOOutputs outputs) {
        switch (outputs.mode) {
            case OFF:
                hoodAppliedVolts = 0.0;
                hoodClosedLoop = false;
                break;
            case POSITION:
                // Clear stale derivative state when re-enabling
                if (!hoodClosedLoop) {
                    hoodController.reset();
                    hoodClosedLoop = true;
                }
                // Soft limits, like the Sparks
                double goal = MathUtil.clamp(outputs.positionSetpoint, 0.0, hoodMaxTravelRotations);
                double feedback = hoodController.calculate(getHoodPosition(), goal);
                double feedforward = hoodKg * Math.cos(hoodSim.getAngleRads());
                hoodAppliedVolts = clampVolts(feedback + feedforward);
                break;
            default:
                break;
        }
    }

    private double getHoodPosition() {
        return Units.radiansToRotations(hoodSim.getAngleRads() - hoodLoweredAngleRad);
    }

    private static double clampVolts(double volts) {
        return MathUtil.clamp(volts, -nominalVoltage, nominalVoltage);
    }

    /** Approximates supply current from stator current and duty cycle. */
    private static double supplyCurrent(double statorCurrent, double appliedVolts) {
        return Math.abs(statorCurrent * appliedVolts / nominalVoltage);
    }
}
