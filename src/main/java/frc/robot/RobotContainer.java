// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.*;
import frc.robot.Constants.OperatorConstants;
import swervelib.SwerveDrive;

import java.io.File;
import java.util.function.Consumer;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.*;
import frc.robot.subsystems.Manipulator;
import frc.robot.subsystems.Algae;
import frc.robot.subsystems.Lights;

import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.SwerveSubsystem;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  //private ExampleSubsystem m_exampleSubsystem;
  private CommandXboxController joystick1;
  private CommandXboxController joystick2;
  //private final GenericHID flyskyController = new GenericHID(Constants.controller.flyskyPort);
  //private final Release m_release = new Release();
  private SwerveSubsystem m_swerveDrive;
  final SendableChooser<Command> autoChooser;
  //private final Release m_release = new Release();
  private final Manipulator m_manip = new Manipulator();
  private final Elevator m_elevator = new Elevator();
   private final Algae m_algae = new Algae();
   private final Lights m_Lights = new Lights();


  //private final Pneumatics m_Pneumatics = new Pneumatics();
  
  
  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    m_swerveDrive =  new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),"swerve"));
    //NamedCommands.registerCommand("RunIntake", new IntakeCommand(m_manip, m_Lights));
    NamedCommands.registerCommand("BasicScore", new BasicScore(m_manip,m_Lights));
    //NamedCommands.registerCommand("TroughScore", new TroughScore(m_manip,m_Lights));
    //NamedCommands.registerCommand("NoRunRun", m_manip.NoRunRun());
    //NamedCommands.registerCommand("Lv1", m_elevator.LVL1());
    NamedCommands.registerCommand("Lv2", m_elevator.LVL2());
    //NamedCommands.registerCommand("Lv3", m_elevator.LVL3());
    //NamedCommands.registerCommand("Trough", m_elevator.Trough());
    //NamedCommands.registerCommand("AlgaeDown", new SequentialCommandGroup(m_algae.down(),m_Lights.green()));
    //NamedCommands.registerCommand("AlgaeUp", new SequentialCommandGroup(m_algae.start(),m_Lights.blue()));
    NamedCommands.registerCommand("DriveToTagRight", new DriveToTagRight(m_swerveDrive)); 
    NamedCommands.registerCommand("DriveToTagLeft", new DriveToTagLeft(m_swerveDrive));
    
    
    // Autochooser must be setup after the named commands
    autoChooser = AutoBuilder.buildAutoChooser("backup");
    autoChooser.onChange((selectedOption) -> {
      // This code will be executed whenever the selected option changes
      PathPlannerAuto AutoPath = new PathPlannerAuto(selectedOption);
      //m_swerveDrive.resetOdometry(AutoPath.getStartingPose());
      m_swerveDrive.resetOdometry(new Pose2d(5.6,5.9,Rotation2d.fromDegrees(-125.6)));
      System.out.println("Selected option: " + selectedOption);

      // Perform actions based on the selected option
    });
    //m_exampleSubsystem = new ExampleSubsystem();
    // Another option that allows you to specify the default auto by its name
    try {
      joystick1 = new CommandXboxController(Constants.controller.xboxPort1);
    } catch (RuntimeException ex) {
      DriverStation.reportError("Error instantiating Xboxcontroller1: " + ex.getMessage(), true);
    }
    try {
      joystick2 = new CommandXboxController(Constants.controller.xboxPort2);
    } catch (RuntimeException ex) {
      DriverStation.reportError("Error instantiating Xboxcontroller2: " + ex.getMessage(), true);
    }
      //private final GenericHID flyskyController = new GenericHID(Constants.controller.flyskyPort);
        

    Command driveRobotOriented = m_swerveDrive.driveRobotRelative(
      () -> MathUtil.applyDeadband(-joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
      () -> MathUtil.applyDeadband(-joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
      () -> -joystick1.getRawAxis(4));

     Command driveFieldOrientedDirectAngle = m_swerveDrive.driveCommand(
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(5), .01));

      Command driveFieldOrientedDirectAngleSim = m_swerveDrive.simDriveCommand(
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
        () -> -joystick1.getRawAxis(5),
        () -> joystick1.getRawAxis(4)
      );
      SmartDashboard.putData("Run Intake", new IntakeCommand(m_manip, m_Lights));
      SmartDashboard.putData("Basic Score", new BasicScore(m_manip,m_Lights));
      SmartDashboard.putData("Trough Score", new TroughScore(m_manip,m_Lights));
      SmartDashboard.putData("Auto Chooser", autoChooser);
      SmartDashboard.putData("Arm up", m_algae.up());
      SmartDashboard.putData("Arm down", m_algae.down());
      SmartDashboard.putData("Arm start", m_algae.start());
      SmartDashboard.putData("Drive To Tag Right", new DriveToTagRight(m_swerveDrive));
      SmartDashboard.putData("Drive To Tag Left", new DriveToTagLeft(m_swerveDrive));
    m_swerveDrive.setDefaultCommand(
      !RobotBase.isSimulation() ? driveRobotOriented: driveFieldOrientedDirectAngle);

      // Configure the trigger bindings
    configureBindings();
    //xboxController.b().onTrue(new ConditionalCommand(new IntakeCommand(m_manip), new BasicScore(m_manip,m_Lights), m_manip.coralSensorsAreNotDetected()));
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
    /*new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
        new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
      */
      /*    m_swerveDrive.new DriveTeleop(
        m_swerveDrive,
        m_xSpeedLimiter,
        m_ySpeedLimiter,
        () -> xboxController.getRawAxis(0),
        () -> -xboxController.getRawAxis(1),
        () -> -xboxController.getRawAxis(3) / 3,
        false,
        this.getPeriod);
      */

   
    

    //joystick2.leftTrigger().toggleOnTrue(new IntakeCommand(m_manip));
    joystick2.leftTrigger().onTrue(new IntakeCommand(m_manip, m_Lights));

    joystick2.rightTrigger().toggleOnTrue(new BasicScore(m_manip,m_Lights));

    joystick2.a().onTrue(m_elevator.Trough());
    joystick2.x().onTrue(m_elevator.LVL1());
    joystick2.y().onTrue(m_elevator.LVL2());
    //joystick2.x().onTrue(m_swerveDrive.driveToTagLeft());
    //joystick2.b().onTrue(m_swerveDrive.driveToTagRight());
    joystick2.b().onTrue(m_elevator.LVL3());
    joystick2.rightBumper().onTrue(new BasicScore(m_manip,m_Lights));
 
   
    joystick1.a().onTrue(new SequentialCommandGroup(m_Lights.green(),m_algae.down()));
    joystick1.x().onTrue(new SequentialCommandGroup(m_algae.start(),m_Lights.blue()));
    joystick1.b().onTrue(new SequentialCommandGroup(m_Lights.green(),m_algae.up()));
    //joystick1.rightBumper().onTrue(new BasicScore(m_manip,m_Lights));
    //joystick1.leftBumper().onTrue(new TroughScore(m_manip,m_Lights));
    joystick1.leftTrigger().onTrue(new DriveToTagLeft(m_swerveDrive));
    joystick1.rightTrigger().onTrue(new DriveToTagRight(m_swerveDrive));

  
    SmartDashboard.putData("Trough", m_elevator.Trough());
    SmartDashboard.putData("Intake", m_elevator.Intake());
    ///SmartDashboard.putData("ExtendClimber", new ExtendClimber(m_Pneumatics));
    //SmartDashboard.putData("RetractClimber", new RetractClimber(m_Pneumatics));
    //SmartDashboard.putData("ExtendChute", new ExtendChute(m_Pneumatics));
    //SmartDashboard.putData("RetractChute", new RetractChute(m_Pneumatics));

      //SmartDashboard.putData("Extend", m_release.Extend());
      //SmartDashboard.putData("Retract", m_release.Retract());
      //Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
      //cancelling on release.
      //m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {

    Command selected = autoChooser.getSelected();
    //String autoName = autoChooser.getSelected().getName();
    //PathPlannerAuto AutoPath = new PathPlannerAuto(autoName);
   // m_swerveDrive.resetOdometry(AutoPath.getStartingPose());
    return selected;
    
  }
}