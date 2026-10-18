package ramtech.os2026.subsystems.intake;

import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import ramtech.os2026.Constants.IntakeConstants;

/**
 * Physics sim implementation of intake IO.
 *
 * <p>
 * Rollers: two Krakens (left leads, right follows opposed) on one shaft, modeled as one DCMotorSim. Deploy: two NEOs on
 * one pivot, modeled as a SingleJointedArmSim. The MAXMotion controller on the Sparks is approximated with a
 * trapezoidal ProfiledPIDController plus physics derived gravity and velocity feedforward.
 *
 * <p>
 * All positions/velocities are reported in mechanism rotations (and rot/s). Position 0 is stowed, positive is deploying
 * out. NOTE: the real IO currently has every conversion factor at 1.0 so it reports motor rotations; set those to match
 * the reductions below so real and sim agree.
 */
public class IntakeIOSim implements IntakeIO {
    // Roller physics
    private static final int rollerMotorCount = 2;
    private static final DCMotor rollerGearbox = DCMotor.getKrakenX60(rollerMotorCount);
    private static final double rollerReduction = 1.0; // TODO: Set actual reduction
    private static final double rollerMoiKgM2 = 0.002; // TODO: Estimate from CAD

    // Deploy physics
    private static final int deployMotorCount = 2;
    private static final DCMotor deployGearbox = DCMotor.getNEO(deployMotorCount);
    private static final double deployReduction = 45.0; // TODO: Set actual reduction
    private static final double deployArmLengthMeters = 0.35; // TODO: Pivot -> roller distance
    private static final double deployArmMassKg = 3.0; // TODO: Estimate from CAD
    private static final double deployStowedAngleRad = Units.degreesToRadians(90.0); // Up
    private static final double deployMaxTravelRotations = 0.3; // ~108 deg, TODO: Match hardstop
    private static final boolean deploySimulateGravity = true;

    // Deploy sim controller (rotations, rot/s, rot/s^2), stands in for MAXMotion
    private static final double deploySimP = 40.0; // Volts per rotation of error
    private static final double deploySimD = 1.0;
    private static final double deploySimMaxVelocity = 1.0;
    private static final double deploySimMaxAcceleration = 4.0;

    private static final double nominalVoltage = 12.0;

    // Physics
    private final DCMotorSim rollerSim = new DCMotorSim(
            LinearSystemId.createDCMotorSystem(rollerGearbox, rollerMoiKgM2, rollerReduction), rollerGearbox);
    private final SingleJointedArmSim deploySim = new SingleJointedArmSim(deployGearbox, deployReduction,
            SingleJointedArmSim.estimateMOI(deployArmLengthMeters, deployArmMassKg), deployArmLengthMeters,
            deployStowedAngleRad - Units.rotationsToRadians(deployMaxTravelRotations), deployStowedAngleRad,
            deploySimulateGravity, deployStowedAngleRad);

    // Control
    private final ProfiledPIDController deployController = new ProfiledPIDController(deploySimP, 0.0, deploySimD,
            new TrapezoidProfile.Constraints(deploySimMaxVelocity, deploySimMaxAcceleration));
    // Volts to hold the arm horizontal (scaled by cos(angle))
    private final double deployKg;
    // Volts per mechanism rot/s
    private final double deployKv;
    private boolean deployClosedLoop = false;

    private double rollerAppliedVolts = 0.0;
    private double deployAppliedVolts = 0.0;

    public IntakeIOSim() {
        double holdTorqueNm = deployArmMassKg * 9.81 * deployArmLengthMeters / 2.0;
        deployKg = deploySimulateGravity ? deployGearbox.getVoltage(holdTorqueNm / deployReduction, 0.0) : 0.0;
        deployKv = Units.rotationsToRadians(deployReduction) / deployGearbox.KvRadPerSecPerVolt;
    }

    @Override
    public void updateInputs(IntakeIOInputs inputs) {
        // Step physics with the voltages chosen last loop
        rollerSim.setInputVoltage(rollerAppliedVolts);
        // Positive voltage deploys (lowers) the arm, which is negative angle for the arm sim
        deploySim.setInputVoltage(-deployAppliedVolts);
        rollerSim.update(0.02);
        deploySim.update(0.02);

        inputs.rollerSignalsOk = StatusCode.OK;

        // Rollers, right is a follower mounted opposed so it reads mirrored
        double rollerRps = rollerSim.getAngularVelocityRPM() / 60.0;
        double rollerSupplyCurrent = supplyCurrent(rollerSim.getCurrentDrawAmps() / rollerMotorCount,
                rollerAppliedVolts);

        inputs.leftRollerMotorConnected = true;
        inputs.leftRollerMotorConfigured = true;
        inputs.leftRollerMotorVoltage = rollerAppliedVolts;
        inputs.leftRollerMotorRps = rollerRps;
        inputs.leftRollerMotorSupplyCurrent = rollerSupplyCurrent;

        inputs.rightRollerMotorConnected = true;
        inputs.rightRollerMotorConfigured = true;
        inputs.rightRollerMotorVoltage = -rollerAppliedVolts;
        inputs.rightRollerMotorRps = -rollerRps;
        inputs.rightRollerMotorSupplyCurrent = rollerSupplyCurrent;

        // Deploy, both sides are on the same pivot and the right Spark is inverted, so they match
        double deployPosition = getDeployPosition();
        double deployRps = getDeployVelocity();
        double deploySupplyCurrent = supplyCurrent(deploySim.getCurrentDrawAmps() / deployMotorCount,
                deployAppliedVolts);

        inputs.leftDeployMotorConnected = true;
        inputs.leftDeployMotorConfigured = true;
        inputs.leftDeployMotorVoltage = deployAppliedVolts;
        inputs.leftDeployMotorRps = deployRps;
        inputs.leftDeployMotorSupplyCurrent = deploySupplyCurrent;
        inputs.leftDeployMotorPosition = deployPosition;

        inputs.rightDeployMotorConnected = true;
        inputs.rightDeployMotorConfigured = true;
        inputs.rightDeployMotorVoltage = deployAppliedVolts;
        inputs.rightDeployMotorRps = deployRps;
        inputs.rightDeployMotorSupplyCurrent = deploySupplyCurrent;
        inputs.rightDeployMotorPosition = deployPosition;
    }

    @Override
    public void applyOutputs(IntakeIOOutputs outputs) {
        switch (outputs.rollerMode) {
            case OFF:
                rollerAppliedVolts = 0.0;
                break;
            case VOLTAGE:
                rollerAppliedVolts = clampVolts(outputs.rollerVoltageSetpoint);
                break;
            default:
                break;
        }
        switch (outputs.deployMode) {
            case OFF:
                deployAppliedVolts = 0.0;
                deployClosedLoop = false;
                break;
            case POSITION:
                deployAppliedVolts = runDeployClosedLoop(outputs.deployPositionSetpoint);
                break;
            case OSCILLATE:
                // Same setpoint math as IntakeIOReal
                double oscPos = Math.cos(((1 / IntakeConstants.cosMultiplier) * outputs.cosTimeSeconds * Math.PI) + 1);
                deployAppliedVolts = runDeployClosedLoop(oscPos);
                break;
            default:
                break;
        }
    }

    /** Runs the profiled controller toward a goal and returns the voltage to apply. */
    private double runDeployClosedLoop(double goalRotations) {
        // Start the profile from where the arm actually is, so it doesn't jump when enabled
        if (!deployClosedLoop) {
            deployController.reset(getDeployPosition(), getDeployVelocity());
            deployClosedLoop = true;
        }
        // Soft limits, like the Sparks
        double goal = MathUtil.clamp(goalRotations, 0.0, deployMaxTravelRotations);
        double feedback = deployController.calculate(getDeployPosition(), goal);

        var setpoint = deployController.getSetpoint();
        double setpointAngleRad = deployStowedAngleRad - Units.rotationsToRadians(setpoint.position);
        // Gravity pulls toward positive position, so hold it back with negative voltage
        double feedforward = -deployKg * Math.cos(setpointAngleRad) + deployKv * setpoint.velocity;

        return clampVolts(feedback + feedforward);
    }

    private double getDeployPosition() {
        return Units.radiansToRotations(deployStowedAngleRad - deploySim.getAngleRads());
    }

    private double getDeployVelocity() {
        return Units.radiansToRotations(-deploySim.getVelocityRadPerSec());
    }

    private static double clampVolts(double volts) {
        return MathUtil.clamp(volts, -nominalVoltage, nominalVoltage);
    }

    /** Approximates supply current from stator current and duty cycle. */
    private static double supplyCurrent(double statorCurrent, double appliedVolts) {
        return Math.abs(statorCurrent * appliedVolts / nominalVoltage);
    }
}
