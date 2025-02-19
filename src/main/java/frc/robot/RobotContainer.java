// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.*;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.ExampleSubsystem;
import swervelib.SwerveDrive;

import java.io.File;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.*;
import frc.robot.subsystems.*;
import frc.robot.subsystems.Elevator;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.Release;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();
  private final CommandXboxController joystick1 = new CommandXboxController(Constants.controller.xboxPort);
  private final GenericHID flyskyController = new GenericHID(Constants.controller.flyskyPort);
  private final SwerveSubsystem m_swerveDrive = new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),"swerve"));
  final SendableChooser<Command> autoChooser;
  //private final Release m_release = new Release();
  private final Manipulator m_manip = new Manipulator();
  private final Elevator m_elevator = new Elevator();
  // Replace with CommandPS4Controller or CommandJoystick if needed
 // private final CommandXboxController m_driverController =
 //     new CommandXboxController(OperatorConstants.kDriverControllerPort);


  
  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    
    autoChooser = AutoBuilder.buildAutoChooser();
    // Another option that allows you to specify the default auto by its name
    // autoChooser = AutoBuilder.buildAutoChooser("My Default Auto");
    SmartDashboard.putData("Auto Chooser", autoChooser);
    SmartDashboard.putData("Trough", m_elevator.Trough());
    SmartDashboard.putData("Intake", m_elevator.Intake());

    Command driveRobotOriented = m_swerveDrive.driveRobotRelative(() -> MathUtil.applyDeadband(flyskyController.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
    () -> MathUtil.applyDeadband(-flyskyController.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
    () -> -flyskyController.getRawAxis(4));

     Command driveFieldOrientedDirectAngle = m_swerveDrive.driveCommand(
        () -> MathUtil.applyDeadband(flyskyController.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
        () -> MathUtil.applyDeadband(-flyskyController.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
        () -> -flyskyController.getRawAxis(5),
        () -> -flyskyController.getRawAxis(4));

      Command driveFieldOrientedDirectAngleSim = m_swerveDrive.simDriveCommand(
        () -> MathUtil.applyDeadband(-flyskyController.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
        () -> MathUtil.applyDeadband(-flyskyController.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
        () -> -flyskyController.getRawAxis(5),
        () -> flyskyController.getRawAxis(4)
      );
      SmartDashboard.putData("Run Intake", new IntakeCommand(m_manip));
      SmartDashboard.putData("Basic Score", new BasicScore(m_manip));
      SmartDashboard.putData("Trough Score", new TroughScore(m_manip));
      NamedCommands.registerCommand("Run Intake", new IntakeCommand(m_manip));
      NamedCommands.registerCommand("Basic Score", new BasicScore(m_manip));
      NamedCommands.registerCommand("Trough Score", new TroughScore(m_manip));

    m_swerveDrive.setDefaultCommand(
      !RobotBase.isSimulation() ? driveFieldOrientedDirectAngle : driveFieldOrientedDirectAngleSim);

      // Configure the trigger bindings
    configureBindings();
    xboxController.a().onTrue(new IntakeCommand(m_manip));
    xboxController.b().onTrue(new BasicScore(m_manip));
    //xboxController.b().onTrue(new ConditionalCommand(new IntakeCommand(m_manip), new BasicScore(m_manip), m_manip.coralSensorsAreNotDetected()));
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
        new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
    joystick1.a().onTrue(m_elevator.Trough());
    joystick1.x().onTrue(m_elevator.LVL1());
    joystick1.y().onTrue(m_elevator.LVL2());
    joystick1.b().onTrue(m_elevator.LVL3());
      //SmartDashboard.putData("Extend", m_release.Extend());
      //SmartDashboard.putData("Retract", m_release.Retract());
    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    //m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    
    return autoChooser.getSelected();
    
  }
}