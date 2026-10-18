// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package ramtech.os2026.subsystems.intake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Timer;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Robot;
import ramtech.os2026.subsystems.intake.IntakeIO.*;
import ramtech.os2026.util.FullSubsystem;

public class Intake extends FullSubsystem {
    // IO
    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();
    private final IntakeIOOutputs outputs = new IntakeIOOutputs();
    private final Timer cosTimer = new Timer();
    // Alerts
    private final Debouncer rollerMotorLeftDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer rollerMotorRightDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer leftDeployMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer rightDeployMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Alert rollerMotorLeftDisconnected = new Alert("Left Intake Roller Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert rollerMotorRightDisconnected = new Alert("Right Intake Roller Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert leftDeployMotorDisconnected = new Alert("Left Intake Deploy Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert rightDeployMotorDisconnected = new Alert("Right Intake Deploy Motor Disconnected!",
            Alert.AlertType.kWarning);

    /** Creates a new Intake. */
    public Intake(IntakeIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        rollerMotorLeftDisconnected.set(
                Robot.showHardwareAlerts() && !rollerMotorLeftDebouncer.calculate(inputs.leftRollerMotorConfigured));
        rollerMotorRightDisconnected.set(
                Robot.showHardwareAlerts() && !rollerMotorRightDebouncer.calculate(inputs.rightRollerMotorConfigured));

        leftDeployMotorDisconnected.set(
                Robot.showHardwareAlerts() && !leftDeployMotorDebouncer.calculate(inputs.leftDeployMotorConnected));
        rightDeployMotorDisconnected.set(
                Robot.showHardwareAlerts() && !rightDeployMotorDebouncer.calculate(inputs.rightDeployMotorConnected));
    }

    @Override
    public void periodicAfterScheduler() {
        outputs.cosTimeSeconds = cosTimer.get();
        io.applyOutputs(outputs); // Set the targets for the motor
        Logger.recordOutput("Intake/Roller/Mode", outputs.rollerMode);
        Logger.recordOutput("Intake/Roller/VoltageSetpoint", outputs.rollerVoltageSetpoint);

        Logger.recordOutput("Intake/Deploy/Mode", outputs.deployMode);
        Logger.recordOutput("Intake/Deploy/PositionSetpoint", outputs.deployPositionSetpoint);

        Logger.recordOutput("Intake/Deploy/CosTimeSeconds", outputs.cosTimeSeconds);
    }

    public double getLeftDeployPosition() {
        return inputs.leftDeployMotorPosition;
    }

    public double getRightDeployPosition() {
        return inputs.rightDeployMotorPosition;
    }

    public void setRollerVoltage(double voltage) {
        outputs.rollerMode = IntakeIORollerOutputMode.VOLTAGE;
        outputs.rollerVoltageSetpoint = voltage;
    }

    public void setDeployPosition(double position) {
        outputs.deployMode = IntakeIODeployOutputMode.POSITION;
        outputs.deployPositionSetpoint = position;
    }

    public void stopRollers() {
        outputs.rollerMode = IntakeIORollerOutputMode.OFF;
        outputs.rollerVoltageSetpoint = 0.0;
    }

    public void stopDeploy() {
        outputs.deployMode = IntakeIODeployOutputMode.OFF;
    }

    public void startOscillation() {
        cosTimer.restart();
        outputs.deployMode = IntakeIODeployOutputMode.OSCILLATE;
    }
}
