// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package ramtech.os2026.subsystems.shooter.flywheel;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import org.littletonrobotics.junction.Logger;
import ramtech.os2026.Robot;
import ramtech.os2026.subsystems.shooter.flywheel.FlywheelIO.*;
import ramtech.os2026.util.FullSubsystem;

public class Flywheel extends FullSubsystem {
    // IO
    private final FlywheelIO io;
    private final FlywheelIOInputsAutoLogged inputs = new FlywheelIOInputsAutoLogged();
    private final FlywheelIOOutputs outputs = new FlywheelIOOutputs();
    // Alerts
    private final Debouncer leftAMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer leftBMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Debouncer rightAMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
    private final Debouncer rightBMotorDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

    private final Alert leftAMotorDisconnected = new Alert("Flywheel Left A Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert leftBMotorDisconnected = new Alert("Flywheel Left B Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert rightAMotorDisconnected = new Alert("Flywheel Right A Motor Disconnected!",
            Alert.AlertType.kWarning);
    private final Alert rightBMotorDisconnected = new Alert("Flywheel Right B Motor Disconnected!",
            Alert.AlertType.kWarning);

    /** Creates a new Flywheel. */
    public Flywheel(FlywheelIO io) {
        this.io = io;
    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
        io.updateInputs(inputs);
        Logger.processInputs("Flywheel", inputs);
        leftAMotorDisconnected
                .set(Robot.showHardwareAlerts() && !leftAMotorDebouncer.calculate(inputs.leftAMotorConnected));
        leftBMotorDisconnected
                .set(Robot.showHardwareAlerts() && !leftBMotorDebouncer.calculate(inputs.leftBMotorConnected));

        rightAMotorDisconnected
                .set(Robot.showHardwareAlerts() && !rightAMotorDebouncer.calculate(inputs.rightAMotorConnected));
        rightBMotorDisconnected
                .set(Robot.showHardwareAlerts() && !rightBMotorDebouncer.calculate(inputs.rightBMotorConnected));
    }

    @Override
    public void periodicAfterScheduler() {
        io.applyOutputs(outputs); // Set the targets for the motor
        Logger.recordOutput("Flywheel/Mode", outputs.mode);
        Logger.recordOutput("Flywheel/VelocitySetpoint", outputs.flywheelVelocitySetpoint);
    }

    public void setVelocity(double velocity) {
        outputs.mode = FlywheelIOOutputMode.VELOCITY;
        outputs.flywheelVelocitySetpoint = velocity;
    }

    public void useCalculation() {
        outputs.mode = FlywheelIOOutputMode.CALCULATED;
    }

    public void stop() {
        outputs.mode = FlywheelIOOutputMode.OFF;
        outputs.flywheelVelocitySetpoint = 0.0;
    }

    public double getVelocity() {
        return ((inputs.leftAMotorRps + inputs.leftBMotorRps + inputs.rightAMotorRps + inputs.rightBMotorRps) / 4.0);
    }
}
