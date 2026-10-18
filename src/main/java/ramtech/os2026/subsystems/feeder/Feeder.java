// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package ramtech.os2026.subsystems.feeder;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Robot;
import ramtech.os2026.subsystems.feeder.FeederIO.*;
import ramtech.os2026.util.FullSubsystem;

public class Feeder extends FullSubsystem {
    // IO
    private final FeederIO io;
    private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
    private final FeederIOOutputs outputs = new FeederIOOutputs();
    // Alerts
    private final Debouncer feederLeftMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer feederRightMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Alert feederLeftMotorDisconnected = new Alert("Feeder Left Roller Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert feederRightMotorDisconnected = new Alert("Feeder Right Roller Motor Disconnected!",
            Alert.AlertType.kWarning);

    /** Creates a new Feeder. */
    public Feeder(FeederIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("Feeder", inputs);
        feederLeftMotorDisconnected.set(
                Robot.showHardwareAlerts() && !feederLeftMotorDebouncer.calculate(inputs.feederLeftMotorConnected));
        feederRightMotorDisconnected.set(
                Robot.showHardwareAlerts() && !feederRightMotorDebouncer.calculate(inputs.feederRightMotorConnected));
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs); // Set the targets for the motor
        Logger.recordOutput("Feeder/Mode", outputs.mode);
        Logger.recordOutput("Feeder/VoltageSetpoint", outputs.feederVoltageSetpoint);
    }

    public void setVoltage(double voltage) {
        outputs.mode = FeederIOOutputMode.VOLTAGE;
        outputs.feederVoltageSetpoint = voltage;
    }

    public void stop() {
        outputs.mode = FeederIOOutputMode.OFF;
        outputs.feederVoltageSetpoint = 0.0;
    }
}
