// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.BeltBedConstants;
import frc.robot.Constants.FeederConstants;
import frc.robot.Constants.HoodConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.PositionControlConfig;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.VisionConstants;
import frc.robot.Constants.VoltageControlConfig;
import frc.robot.commands.DriveCommands;
import frc.robot.commands.IntakeBedCommand;
import frc.robot.subsystems.beltbed.BeltBed;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOSpark;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.ShootingIntakeCoordinator;
import frc.robot.subsystems.shooter.DrumCalculator;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.util.MotorIO;
import frc.robot.util.MotorIOSparkMax;
import frc.robot.util.MotorIOTalonFX;
import frc.robot.util.RobotState;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Intake intake;
  private final BeltBed beltBed;
  private final ShootingIntakeCoordinator shootingIntakeCoordinator;
  private final Feeder feeder;
  private final Hood hood;
  private final Shooter shooter;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        break;
    }

    vision =
        new Vision(
            drive::addVisionMeasurement,
            Constants.currentMode == Constants.Mode.REAL
                ? new VisionIOLimelight(
                    VisionConstants.limelightName,
                    drive::getRotation,
                    drive::getYawVelocityRadPerSec,
                    drive::isGyroConnected)
                : new VisionIO() {});

    intake =
        new Intake(
            createPositionMotorIO(
                IntakeConstants.leftDeployCanId, IntakeConstants.leftDeployControl),
            createPositionMotorIO(
                IntakeConstants.rightDeployCanId, IntakeConstants.rightDeployControl),
            createRollerMotorIO(IntakeConstants.leftRollerCanId, IntakeConstants.leftRollerControl),
            createRollerMotorIO(
                IntakeConstants.rightRollerCanId, IntakeConstants.rightRollerControl));
    beltBed =
        new BeltBed(
            createPositionMotorIO(BeltBedConstants.pivotCanId, BeltBedConstants.pivotControl),
            createMechanismMotorIO(BeltBedConstants.rollerCanId));
    shootingIntakeCoordinator =
        new ShootingIntakeCoordinator(
            intake,
            beltBed,
            () -> RobotState.getInstance().getGlobalState() == RobotState.GlobalStates.SHOOTING);
    feeder =
        new Feeder(
            createMechanismMotorIO(FeederConstants.leftRollerCanId),
            createMechanismMotorIO(FeederConstants.rightRollerCanId));
    hood =
        new Hood(
            createMechanismMotorIO(HoodConstants.leftPivotCanId),
            createMechanismMotorIO(HoodConstants.rightPivotCanId));
    shooter =
        new Shooter(
            createMechanismMotorIO(ShooterConstants.drumLeftACanId),
            createMechanismMotorIO(ShooterConstants.drumLeftBCanId),
            createMechanismMotorIO(ShooterConstants.drumRightACanId),
            createMechanismMotorIO(ShooterConstants.drumRightBCanId),
            drive::getPose);

    RobotState.getInstance()
        .setPoseSupplier(drive::getPose); // TODO: Make these point to real systems
    RobotState.getInstance().setSpeedSupplier(drive::getChassisSpeeds);
    // Shared state and the shooter both read the drivetrain's live estimated field pose.
    RobotState.getInstance().setPoseSupplier(drive::getPose);
    // RobotState.getInstance().setSpeedSupplier(drive::getChassisSpeeds);
    // RobotState.getInstance().setModuleStateSupplier(drive::getModuleStates);
    // RobotState.getInstance().setAccelerationSupplier(drive::getAcceleration);
    // RobotState.getInstance().setFlywheelRpsSupplier(flywheel::getAverageVelocity);
    // RobotState.getInstance().setHoodAngleSupplier(hood::getHoodAngle);
    // RobotState.getInstance().setGyroAngleRateSupplier(drive::getGyroAngleRate);

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
    autoChooser.addOption(
        "Intake OUT / Bed DOWN", new IntakeBedCommand(intake, beltBed, Intake.Position.OUT));
    autoChooser.addOption(
        "Intake IN / Bed UP", new IntakeBedCommand(intake, beltBed, Intake.Position.IN));

    // Physically position the disabled pivots before establishing their motor encoder references.
    SmartDashboard.putData(
        "Mechanisms/Set intake IN reference (disabled)",
        Commands.runOnce(() -> intake.establishInReference(), intake).ignoringDisable(true));
    SmartDashboard.putData(
        "Mechanisms/Set bed DOWN reference (disabled)",
        Commands.runOnce(() -> beltBed.establishDownReference(), beltBed).ignoringDisable(true));

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // Speed requests do not interrupt the separate intake/bed pivot sequence.
    controller
        .leftTrigger()
        .onTrue(Commands.runOnce(() -> intake.requestIntakeSpeed(true)).ignoringDisable(true))
        .onFalse(Commands.runOnce(() -> intake.requestIntakeSpeed(false)).ignoringDisable(true));
    controller
        .rightTrigger()
        .onTrue(Commands.runOnce(() -> intake.requestReverse(true)).ignoringDisable(true))
        .onFalse(Commands.runOnce(() -> intake.requestReverse(false)).ignoringDisable(true));

    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.kZero));

    // Shoot while right trigger is held: left stick drives x/y, heading is locked so the drum
    // faces the target, and command_shoot raises the hood to the calculated angle.
    controller
        .rightTrigger()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                    drive,
                    () -> -controller.getLeftY(),
                    () -> -controller.getLeftX(),
                    () -> DrumCalculator.getInstance().getTargetHeading())
                .beforeStarting(() -> DrumCalculator.getInstance().setCommandShoot(true))
                .finallyDo(() -> DrumCalculator.getInstance().setCommandShoot(false)));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));
  }

  public void updateShootingIntake() {
    intake.setShooting(
        RobotState.getInstance().getGlobalState() == RobotState.GlobalStates.SHOOTING);
    shootingIntakeCoordinator.periodic();
  }

  /** Only real mode creates CAN devices. Mechanism physics simulation is not implemented yet. */
  private static MotorIO createMechanismMotorIO(int canId) {
    return Constants.currentMode == Constants.Mode.REAL
        ? new MotorIOSparkMax(canId)
        : new MotorIO() {};
  }

  private static MotorIO createPositionMotorIO(int canId, PositionControlConfig config) {
    return Constants.currentMode == Constants.Mode.REAL
        ? new MotorIOSparkMax(canId, config)
        : new MotorIO() {};
  }

  private static MotorIO createRollerMotorIO(int canId, VoltageControlConfig config) {
    return Constants.currentMode == Constants.Mode.REAL
        ? new MotorIOTalonFX(canId, config)
        : new MotorIO() {};
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    Command selectedAuto = autoChooser.get();
    // A selected pivot setup command overrides automatic deployment.
    if (selectedAuto != null
        && (selectedAuto.getRequirements().contains(intake)
            || selectedAuto.getRequirements().contains(beltBed))) {
      return selectedAuto;
    }
    return Commands.parallel(
        new IntakeBedCommand(intake, beltBed, Intake.Position.OUT),
        selectedAuto != null ? selectedAuto : Commands.none());
  }
}
