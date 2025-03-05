package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

public final class IntakeCommand extends SequentialCommandGroup {
 Manipulator m_manip;

  public IntakeCommand( Manipulator m_manip) {
    super(
        m_manip.Intake().until((m_manip::coralSensor1IsDetected))
        //m_manip.HalfIntake().until(m_manip::coralSensor2IsDetected),
        //new WaitCommand(.5),
        //new WaitUntilCommand(m_manip::coralSensor1IsNotDetected),
        //m_manip.NoRunRun()
      // Run end commands at this point
    );

    addRequirements(m_manip);

    this.m_manip=m_manip;
  }
  
}