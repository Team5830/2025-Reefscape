// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.*;
import frc.robot.Constants.OperatorConstants;
import swervelib.SwerveDrive;

import java.io.File;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.math.MathUtil;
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
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.commands.*;
import frc.robot.subsystems.*;
import frc.robot.subsystems.Elevator;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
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
  private ExampleSubsystem m_exampleSubsystem;
  private CommandXboxController joystick1;
  private CommandXboxController joystick2;
  //private final GenericHID flyskyController = new GenericHID(Constants.controller.flyskyPort);
  //private final Release m_release = new Release();
  private SwerveSubsystem m_swerveDrive;
  final SendableChooser<Command> autoChooser;
  //private final Release m_release = new Release();
  private final Manipulator m_manip = new Manipulator();
  private final Elevator m_elevator = new Elevator();
  private final Pneumatics m_Pneumatics = new Pneumatics();
  
  
  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    NamedCommands.registerCommand("RunIntake", new IntakeCommand(m_manip));
    NamedCommands.registerCommand("BasicScore", new BasicScore(m_manip));
    NamedCommands.registerCommand("TroughScore", Commands.repeatingSequence(new TroughScore(m_manip)).withTimeout(2));
    m_swerveDrive =  new SwerveSubsystem(new File(Filesystem.getDeployDirectory(),"swerve"));
    // Autochooser must be setup after the named commands
    autoChooser = AutoBuilder.buildAutoChooser("backup");
    
    m_exampleSubsystem = new ExampleSubsystem();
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
      () -> Math.pow(MathUtil.applyDeadband(joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),3),
      () -> Math.pow(MathUtil.applyDeadband(joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),3),
      () -> Math.pow(joystick1.getRawAxis(4),3));

     Command driveFieldOrientedDirectAngle = m_swerveDrive.driveCommand(
        () -> Math.pow(MathUtil.applyDeadband(joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),3),
        () -> Math.pow(MathUtil.applyDeadband(joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),3),
        () -> joystick1.getRawAxis(5),
        () -> joystick1.getRawAxis(4));

      Command driveFieldOrientedDirectAngleSim = m_swerveDrive.simDriveCommand(
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(1), Constants.controller.LEFT_Y_DEADBAND),
        () -> MathUtil.applyDeadband(-joystick1.getRawAxis(0), Constants.controller.LEFT_X_DEADBAND),
        () -> -joystick1.getRawAxis(5),
        () -> joystick1.getRawAxis(4)
      );
      SmartDashboard.putData("Run Intake", new IntakeCommand(m_manip));
      SmartDashboard.putData("Basic Score", new BasicScore(m_manip));
      SmartDashboard.putData("Trough Score", new TroughScore(m_manip));
      SmartDashboard.putData("Auto Chooser", autoChooser);
    m_swerveDrive.setDefaultCommand(
      !RobotBase.isSimulation() ? driveRobotOriented: driveFieldOrientedDirectAngleSim);

      // Configure the trigger bindings
    configureBindings();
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

        Command setJ1RumbleRight = new InstantCommand(()->joystick1.setRumble(RumbleType.kRightRumble, 0.7));
        Command setJ1RumbleLeft  = new InstantCommand(()->joystick1.setRumble(RumbleType.kLeftRumble, 0.7));
        Command setJ1RumbleBoth  = new InstantCommand(()->joystick1.setRumble(RumbleType.kBothRumble, 0.7));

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

   
    joystick1.leftTrigger().onTrue(new IntakeCommand(m_manip));
    joystick1.rightTrigger().toggleOnTrue(new BasicScore(m_manip));

    //joystick2.leftTrigger().toggleOnTrue(new IntakeCommand(m_manip));
    joystick2.leftTrigger().onTrue(new IntakeCommand(m_manip));

    joystick2.rightTrigger().toggleOnTrue(new BasicScore(m_manip));

    joystick2.a().onTrue(m_elevator.Trough());
    //joystick2.x().onTrue(m_elevator.LVL1());
    joystick2.x().onTrue(m_swerveDrive.testDriveToTag());
    joystick2.y().onTrue(m_elevator.LVL2());
    joystick2.b().onTrue(m_elevator.LVL3());
    joystick2.rightBumper().onTrue(new BasicScore(m_manip));

   
    joystick1.a().onTrue(m_elevator.Trough());
    
    //joystick1.x().onTrue(m_swerveDrive.driveToTag());
    //joystick1.x().onTrue(m_swerveDrive.driveToTag().andThen(new ConditionalCommand(setJ1RumbleRight, new WaitCommand(0.0), ()->m_swerveDrive.targetTagID>0)));
    joystick1.y().toggleOnTrue(m_swerveDrive.testDriveToTag());
    joystick1.b().onTrue(m_elevator.LVL3());
    joystick1.rightBumper().onTrue(new BasicScore(m_manip));

    joystick2.back().onTrue(new ExtendChute(m_Pneumatics));
    joystick2.start().onTrue(new ExtendClimber (m_Pneumatics));

    joystick1.leftBumper().onTrue(new TroughScore(m_manip));

    SmartDashboard.putData("Drive to Tag", m_swerveDrive.testDriveToTag2());
    SmartDashboard.putData("Drive to Right of Tag", m_swerveDrive.testDriveToTagRight());
    SmartDashboard.putData("Drive to Left of Tag", m_swerveDrive.testDriveToTagLeft());
    SmartDashboard.putData("Trough", m_elevator.Trough());
    SmartDashboard.putData("Intake", m_elevator.Intake());
    SmartDashboard.putData("Tag Pose", new InstantCommand(m_swerveDrive::testGetTagPose));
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
    
    return autoChooser.getSelected();
    
  }
}