package ramtech.os2026.subsystems.beltbed;

import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * Physics sim implementation of belt bed IO.
 *
 * <p>
 * Roller: one NEO on a SparkMax, modeled as a DCMotorSim. Pivot: one Kraken on a TalonFX, modeled as a
 * SingleJointedArmSim. The TalonFX PositionVoltage loop is approximated with a PIDController plus physics derived
 * gravity feedforward.
 *
 * <p>
 * All positions/velocities are reported in mechanism rotations (and rot/s). Position 0 is the lowered position,
 * positive raises the bed. NOTE: the real pivot config has SensorToMechanismRatio = 1.0 so it reports rotor rotations;
 * set it to pivotReduction so real and sim agree.
 */
public class BeltBedIOSim implements BeltBedIO {
    // Roller physics
    private static final DCMotor rollerGearbox = DCMotor.getNEO(1);
    private static final double rollerReduction = 3.0; // TODO: Set actual reduction
    private static final double rollerMoiKgM2 = 0.003; // TODO: Estimate from CAD

    // Pivot physics
    private static final DCMotor pivotGearbox = DCMotor.getKrakenX60(1);
    private static final double pivotReduction = 60.0; // TODO: Set actual reduction
    private static final double pivotArmLengthMeters = 0.4; // TODO: Pivot -> bed CoM * 2
    private static final double pivotArmMassKg = 4.0; // TODO: Estimate from CAD
    private static final double pivotLoweredAngleRad = Units.degreesToRadians(0.0);
    private static final double pivotMaxTravelRotations = 0.25; // 90 deg, TODO: Match hardstop
    private static final boolean pivotSimulateGravity = true;

    // Pivot sim controller (rotations), stands in for the TalonFX Slot0 gains
    private static final double pivotSimP = 60.0; // Volts per rotation of error
    private static final double pivotSimD = 3.0;

    private static final double nominalVoltage = 12.0;

    // Physics
    private final DCMotorSim rollerSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(rollerGearbox, rollerMoiKgM2, rollerReduction), rollerGearbox);
    private final SingleJointedArmSim pivotSim = new SingleJointedArmSim(pivotGearbox, pivotReduction,
            SingleJointedArmSim.estimateMOI(pivotArmLengthMeters, pivotArmMassKg), pivotArmLengthMeters,
            pivotLoweredAngleRad, pivotLoweredAngleRad + Units.rotationsToRadians(pivotMaxTravelRotations),
            pivotSimulateGravity, pivotLoweredAngleRad);

    // Control
    private final PIDController pivotController = new PIDController(pivotSimP, 0.0, pivotSimD);
    // Volts to hold the bed horizontal (scaled by cos(angle))
    private final double pivotKg;
    private boolean pivotClosedLoop = false;

    private double rollerAppliedVolts = 0.0;
    private double pivotAppliedVolts = 0.0;

    public BeltBedIOSim() {
        double holdTorqueNm = pivotArmMassKg * 9.81 * pivotArmLengthMeters / 2.0;
        pivotKg = pivotSimulateGravity ? pivotGearbox.getVoltage(holdTorqueNm / pivotReduction, 0.0) : 0.0;
    }

    @Override
    public void updateInputs(BeltBedIOInputs inputs) {
        // Step physics with the voltages chosen last loop
        rollerSim.setInputVoltage(rollerAppliedVolts);
        pivotSim.setInputVoltage(pivotAppliedVolts);
        rollerSim.update(0.02);
        pivotSim.update(0.02);

        inputs.pivotSignalsOk = StatusCode.OK;

        inputs.beltMotorConnected = true;
        inputs.beltMotorConfigured = true;
        inputs.beltMotorVoltage = rollerAppliedVolts;
        inputs.beltMotorRps = rollerSim.getAngularVelocityRPM() / 60.0;
        inputs.beltMotorSupplyCurrent = supplyCurrent(rollerSim.getCurrentDrawAmps(), rollerAppliedVolts);

        inputs.pivotMotorConnected = true;
        inputs.pivotMotorConfigured = true;
        inputs.pivotMotorVoltage = pivotAppliedVolts;
        inputs.pivotMotorRps = Units.radiansToRotations(pivotSim.getVelocityRadPerSec());
        inputs.pivotMotorSupplyCurrent = supplyCurrent(pivotSim.getCurrentDrawAmps(), pivotAppliedVolts);
        inputs.pivotMotorPosition = getPivotPosition();
    }

    @Override
    public void applyOutputs(BeltBedIOOutputs outputs) {
        switch (outputs.beltMode) {
            case OFF:
                rollerAppliedVolts = 0.0;
                break;
            case VOLTAGE:
                rollerAppliedVolts = clampVolts(outputs.beltVoltageSetpoint);
                break;
            default:
                break;
        }
        switch (outputs.pivotMode) {
            case OFF:
                pivotAppliedVolts = 0.0;
                pivotClosedLoop = false;
                break;
            case POSITION:
                // Clear stale derivative state when re-enabling
                if (!pivotClosedLoop) {
                    pivotController.reset();
                    pivotClosedLoop = true;
                }
                // Soft limits, like the TalonFX
                double goal = MathUtil.clamp(outputs.pivotPositionSetpoint, 0.0, pivotMaxTravelRotations);
                double feedback = pivotController.calculate(getPivotPosition(), goal);
                double feedforward = pivotKg * Math.cos(pivotSim.getAngleRads());
                pivotAppliedVolts = clampVolts(feedback + feedforward);
                break;
            default:
                break;
        }
    }

    private double getPivotPosition() {
        return Units.radiansToRotations(pivotSim.getAngleRads() - pivotLoweredAngleRad);
    }

    private static double clampVolts(double volts) {
        return MathUtil.clamp(volts, -nominalVoltage, nominalVoltage);
    }

    /** Approximates supply current from stator current and duty cycle. */
    private static double supplyCurrent(double statorCurrent, double appliedVolts) {
        return Math.abs(statorCurrent * appliedVolts / nominalVoltage);
    }
}
