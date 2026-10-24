// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package ramtech.os2026.subsystems.shooter.hood;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Robot;
import ramtech.os2026.subsystems.shooter.hood.HoodIO.HoodIOOutputMode;
import ramtech.os2026.subsystems.shooter.hood.HoodIO.HoodIOOutputs;
import ramtech.os2026.util.FullSubsystem;

public class Hood extends FullSubsystem {
    // IO
    private final HoodIO io;
    private final HoodIOInputsAutoLogged inputs = new HoodIOInputsAutoLogged();
    private final HoodIOOutputs outputs = new HoodIOOutputs();
    // Alerts
    private final Debouncer leftMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer rightMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Alert leftMotorDisconnected = new Alert("Belt Bed Roller Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert rightMotorDisconnected = new Alert("Belt Bed Pivot Motor Disconnected!",
            Alert.AlertType.kWarning);

    /** Creates a new Belt Bed. */
    public Hood(HoodIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("Hood", inputs);
        leftMotorDisconnected
                .set(Robot.showHardwareAlerts() && !leftMotorDebouncer.calculate(inputs.leftMotorConnected));
        rightMotorDisconnected
                .set(Robot.showHardwareAlerts() && !rightMotorDebouncer.calculate(inputs.rightMotorConnected));
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs); // Set the targets for the motor
        Logger.recordOutput("Hood/Mode", outputs.mode);
        Logger.recordOutput("Hood/PositionSetpoint", outputs.positionSetpoint);
    }

    public double getHoodAngle() {
        return inputs.leftMotorPosition;
    }

    public void useCalculation() {
        outputs.mode = HoodIOOutputMode.CALCULATED;
    }

    public void setPivotPosition(double position) {
        outputs.mode = HoodIOOutputMode.POSITION;
        outputs.positionSetpoint = position;
    }

    public void stop() {
        outputs.mode = HoodIOOutputMode.OFF;
    }

}
