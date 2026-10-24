// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package ramtech.os2026.subsystems.beltbed;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Robot;
import ramtech.os2026.subsystems.beltbed.BeltBedIO.BeltBedIOOutputs;
import ramtech.os2026.subsystems.beltbed.BeltBedIO.BeltBedIOPivotOutputMode;
import ramtech.os2026.subsystems.beltbed.BeltBedIO.BeltBedIORollerOutputMode;
import ramtech.os2026.util.FullSubsystem;

public class BeltBed extends FullSubsystem {
    // IO
    private final BeltBedIO io;
    private final BeltBedIOInputsAutoLogged inputs = new BeltBedIOInputsAutoLogged();
    private final BeltBedIOOutputs outputs = new BeltBedIOOutputs();
    // Alerts
    private final Debouncer rollerMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer pivotMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Alert rollerMotorDisconnected = new Alert("Belt Bed Roller Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert pivotMotorDisconnected = new Alert("Belt Bed Pivot Motor Disconnected!",
            Alert.AlertType.kWarning);

    /** Creates a new Belt Bed. */
    public BeltBed(BeltBedIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("BeltBed", inputs);
        rollerMotorDisconnected
                .set(Robot.showHardwareAlerts() && !rollerMotorDebouncer.calculate(inputs.beltMotorConnected));
        pivotMotorDisconnected
                .set(Robot.showHardwareAlerts() && !pivotMotorDebouncer.calculate(inputs.pivotMotorConnected));
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs); // Set the targets for the motor
        Logger.recordOutput("BeltBed/Roller/Mode", outputs.beltMode);
        Logger.recordOutput("BeltBed/Roller/VoltageSetpoint", outputs.beltVoltageSetpoint);

        Logger.recordOutput("BeltBed/Pivot/Mode", outputs.pivotMode);
        Logger.recordOutput("BeltBed/Pivot/PositionSetpoint", outputs.pivotPositionSetpoint);
    }

    public double getPivotPosition() {
        return inputs.pivotMotorPosition;
    }

    public void setRollerVoltage(double voltage) {
        outputs.beltMode = BeltBedIORollerOutputMode.VOLTAGE;
        outputs.beltVoltageSetpoint = voltage;
    }

    public void setAuto() {
        outputs.pivotMode = BeltBedIOPivotOutputMode.AUTO;
    }

    public void setPivotPosition(double position) {
        outputs.pivotMode = BeltBedIOPivotOutputMode.POSITION;
        outputs.pivotPositionSetpoint = position;
    }

    public void setVoltage(double voltage) {
        outputs.pivotMode = BeltBedIOPivotOutputMode.VOLTAGE;
        outputs.pivotVoltage = voltage;
    }

    public void stopRollers() {
        outputs.beltMode = BeltBedIORollerOutputMode.OFF;
        outputs.beltVoltageSetpoint = 0.0;
    }

    public void stopPivot() {
        outputs.pivotMode = BeltBedIOPivotOutputMode.OFF;
    }
}
