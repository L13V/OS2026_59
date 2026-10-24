// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package ramtech.os2026;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import ramtech.os2026.Constants.IntakeConstants;
import ramtech.os2026.commands.DriveCommands;
import ramtech.os2026.subsystems.beltbed.BeltBed;
import ramtech.os2026.subsystems.beltbed.BeltBedIO;
import ramtech.os2026.subsystems.beltbed.BeltBedIOReal;
import ramtech.os2026.subsystems.beltbed.BeltBedIOSim;
import ramtech.os2026.subsystems.drive.Drive;
import ramtech.os2026.subsystems.drive.GyroIO;
import ramtech.os2026.subsystems.drive.GyroIOPigeon2;
import ramtech.os2026.subsystems.drive.ModuleIO;
import ramtech.os2026.subsystems.drive.ModuleIOSim;
import ramtech.os2026.subsystems.drive.ModuleIOSpark;
import ramtech.os2026.subsystems.feeder.Feeder;
import ramtech.os2026.subsystems.feeder.FeederIO;
import ramtech.os2026.subsystems.feeder.FeederIOReal;
import ramtech.os2026.subsystems.feeder.FeederIOSim;
import ramtech.os2026.subsystems.intake.Intake;
import ramtech.os2026.subsystems.intake.IntakeIO;
import ramtech.os2026.subsystems.intake.IntakeIOReal;
import ramtech.os2026.subsystems.intake.IntakeIOSim;
import ramtech.os2026.subsystems.shooter.ShotCalculator;
import ramtech.os2026.subsystems.shooter.flywheel.Flywheel;
import ramtech.os2026.subsystems.shooter.flywheel.FlywheelIO;
import ramtech.os2026.subsystems.shooter.flywheel.FlywheelIOReal;
import ramtech.os2026.subsystems.shooter.flywheel.FlywheelIOSim;
import ramtech.os2026.subsystems.shooter.hood.Hood;
import ramtech.os2026.subsystems.shooter.hood.HoodIO;
import ramtech.os2026.subsystems.shooter.hood.HoodIOReal;
import ramtech.os2026.subsystems.shooter.hood.HoodIOSim;
import ramtech.os2026.subsystems.vision.Vision;
import ramtech.os2026.subsystems.vision.VisionConstants;
import ramtech.os2026.subsystems.vision.VisionIO;
import ramtech.os2026.subsystems.vision.VisionIOPhotonVision;
import ramtech.os2026.subsystems.vision.VisionIOPhotonVisionSim;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a "declarative" paradigm, very
 * little robot logic should actually be handled in the {@link Robot} periodic methods (other than the scheduler calls).
 * Instead, the structure of the robot (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
    // Subsystems
    private final Drive drive;
    private final Intake intake;
    private final BeltBed beltbed;
    private final Feeder feeder;
    private final Flywheel flywheel;
    private final Hood hood;

    private final Vision vision;

    // Controller
    private final CommandXboxController controller = new CommandXboxController(0);

    // Dashboard inputs
    private final LoggedDashboardChooser<Command> autoChooser;

    /** The container for the robot. Contains subsystems, OI devices, and commands. */
    public RobotContainer() { // TODO: add vision init

        // deploy_intake
        // intake
        // shoot

        switch (Constants.currentMode) {
            case REAL:
                // Real robot, instantiate hardware IO implementations
                drive = new Drive(new GyroIOPigeon2(), new ModuleIOSpark(0), new ModuleIOSpark(1), new ModuleIOSpark(2),
                        new ModuleIOSpark(3));
                intake = new Intake(new IntakeIOReal());
                beltbed = new BeltBed(new BeltBedIOReal());
                feeder = new Feeder(new FeederIOReal());
                flywheel = new Flywheel(new FlywheelIOReal());
                hood = new Hood(new HoodIOReal());
                vision = new Vision(drive::addVisionMeasurement,
                        new VisionIOPhotonVision("RamCam", VisionConstants.robotToRamCam));
                break;

            case SIM:
                // Sim robot, instantiate physics sim IO implementations
                drive = new Drive(new GyroIO() {}, new ModuleIOSim(), new ModuleIOSim(), new ModuleIOSim(),
                        new ModuleIOSim());

                intake = new Intake(new IntakeIOSim());
                beltbed = new BeltBed(new BeltBedIOSim());
                feeder = new Feeder(new FeederIOSim());
                flywheel = new Flywheel(new FlywheelIOSim());
                hood = new Hood(new HoodIOSim());
                vision = new Vision(drive::addVisionMeasurement, new VisionIOPhotonVisionSim(VisionConstants.name,
                        VisionConstants.robotToRamCam, drive::getPose));
                break;

            default:
                // Replayed robot, disable IO implementations
                drive = new Drive(new GyroIO() {}, new ModuleIO() {}, new ModuleIO() {}, new ModuleIO() {},
                        new ModuleIO() {});
                intake = new Intake(new IntakeIO() {});
                beltbed = new BeltBed(new BeltBedIO() {});
                feeder = new Feeder(new FeederIO() {});
                flywheel = new Flywheel(new FlywheelIO() {});
                hood = new Hood(new HoodIO() {});
                vision = new Vision(drive::addVisionMeasurement, new VisionIO() {});

                break;
        }

        RobotState.getInstance().setPoseSupplier(drive::getPose);
        RobotState.getInstance().setleftintake(intake::getLeftDeployPosition);
        RobotState.getInstance().setrightintake(intake::getRightDeployPosition);

        RobotState.getInstance().setSpeedSupplier(drive::getChassisSpeeds);
        RobotState.getInstance().setModuleStateSupplier(drive::getModuleStates);
        RobotState.getInstance().setAccelerationSupplier(drive::getAcceleration);
        RobotState.getInstance().setFlywheelRpsSupplier(flywheel::getVelocity);
        RobotState.getInstance().setHoodAngleSupplier(hood::getHoodAngle);
        RobotState.getInstance().setGyroAngleRateSupplier(drive::getGyroAngleRate);

        NamedCommands.registerCommand("shoot", shoot());

        NamedCommands.registerCommand("deploy_intake", deploy_intake());
        NamedCommands.registerCommand("intake", intake());

        // Set up auto routines
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

        // Set up SysId routines
        autoChooser.addOption("Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
        autoChooser.addOption("Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
        autoChooser.addOption("Drive SysId (Quasistatic Forward)",
                drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption("Drive SysId (Quasistatic Reverse)",
                drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
        autoChooser.addOption("Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
        autoChooser.addOption("Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

        // Configure the button bindings
        configureButtonBindings();
    }

    /**
     * Use this method to define your button->command mappings. Buttons can be created by instantiating a
     * {@link GenericHID} or one of its subclasses ({@link edu.wpi.first.wpilibj.Joystick} or {@link XboxController}),
     * and then passing it to a {@link edu.wpi.first.wpilibj2.command.button.JoystickButton}.
     */
    private void configureButtonBindings() {
        // Default command, normal field-relative drive
        drive.setDefaultCommand(DriveCommands.joystickDrive(drive, () -> -controller.getLeftY(),
                () -> -controller.getLeftX(), () -> -controller.getRightX()));

        // SOTM
        controller.rightTrigger()
                .whileTrue(DriveCommands.joystickDriveAtAngle(drive, () -> -controller.getLeftY(),
                        () -> -controller.getLeftX(),
                        () -> Rotation2d.fromDegrees(ShotCalculator.getInstance().getLatest().robotTargetAngle())));

        // Rotation2d hello = new (0)
        // Intake
        controller.leftTrigger().whileTrue(intake());
        controller.leftBumper().whileTrue(outake());
        // Intake
        // controller.a().whileTrue(lower_belt_bed());

        controller.x().whileTrue(lower_hood());

        controller.rightTrigger().onTrue(Commands.runOnce(() -> ShotCalculator.getInstance().requestShot(true)))
                .onFalse(Commands.runOnce(() -> ShotCalculator.getInstance().requestShot(false)));

        controller.rightTrigger().and(() -> ShotCalculator.getInstance().getLatest().shootingReady())
                .whileTrue(shoot());

        controller.rightBumper().whileTrue(pass());

        // // Shoot
        // Reset gyro to 0° when B button is pressed
        controller.start().onTrue(Commands.runOnce(() -> drive.resetGyro()).ignoringDisable(true));
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    public Command intake() {
        return Commands.startEnd(() -> {
            intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
            intake.setRollerVoltage(13);
            beltbed.setAuto();
            // beltbed.setVoltage(0.0);
            // beltbed.set
        }, () -> {
            intake.stopRollers();
            // beltbed.setVoltage(0.0);
        });
    }

    public Command deploy_intake() {
        return new InstantCommand(() -> {
            intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
            beltbed.setAuto();
        });
    }

    public Command outake() {
        return Commands.startEnd(() -> {
            intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
            intake.setRollerVoltage(-13);
            beltbed.setRollerVoltage(-7);
            feeder.setVoltage(-7.0);
        }, () -> intake.stopRollers());
    }

    public Command shoot() {
        return Commands.sequence(
                // On first press
                Commands.run(() -> {
                    // On first press
                    intake.setRollerVoltage(4);
                    beltbed.setRollerVoltage(13);
                    feeder.setVoltage(13);
                    // flywheel.setVelocity(60);
                    flywheel.useCalculation();
                    hood.useCalculation();
                }, intake, beltbed, feeder, flywheel).withTimeout(999.0),
                // After 3 seconds
                Commands.runOnce(() -> {
                    // After 3 seconds
                    // intake.startOscillation();
                }))
                // When button released
                .finallyDo(interrupted -> {
                    // When button released
                    intake.stopRollers();
                    intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
                    beltbed.stopRollers();
                    feeder.stop();
                    // hood.setPivotPosition(0);
                    //

                });
    }

    public Command intake_osc() {
        return Commands.sequence(new WaitCommand(3.0), Commands.runOnce(() -> {
            // After 3 seconds
            intake.startOscillation();
        })).finallyDo((interrupted -> {
            intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
        }));
    }

    public Command pass() {
        return Commands.sequence(Commands.run(() -> {
            intake.setRollerVoltage(4);
            beltbed.setRollerVoltage(13);
            feeder.setVoltage(13);
            flywheel.setVelocity(85);
            hood.setPivotPosition(33);
        }, intake, beltbed, feeder, flywheel).withTimeout(999.0),
                // After 3 seconds
                Commands.runOnce(() -> {
                    // After 3 seconds
                    // intake.startOscillation();

                }))
                // When button released
                .finallyDo(interrupted -> {
                    // When button released
                    intake.stopRollers();
                    intake.setDeployPosition(IntakeConstants.reverseSoftLimit);
                    beltbed.stopRollers();
                    feeder.stop();
                    hood.setPivotPosition(0);

                    //

                });
    }

    public Command lower_hood() {
        return Commands.runOnce(() -> {
            // On first press
            hood.setPivotPosition(0);
        }, hood);
    }

    // public Command lower_belt_bed() {
    //     return Commands.startEnd(() -> {
    //         // On first press
    //         beltbed.setVoltage(-0.35);
    //     }, () -> {
    //         // On first press
    //         beltbed.setVoltage(0);
    //     }, beltbed);
    // }

    public Command lower_belt_bed() {
        return Commands.runOnce(() -> {
            // On first press
            beltbed.setVoltage(3);
        }, beltbed);
    }

}
