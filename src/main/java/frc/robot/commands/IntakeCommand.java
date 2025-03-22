package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.Lights;


public final class IntakeCommand extends SequentialCommandGroup {
 Manipulator m_manip;

  public IntakeCommand( Manipulator m_manip, Lights m_Lights) {
    super(
        m_Lights.gradient(),
        new InstantCommand(() -> m_manip.setIntake()),
        new WaitUntilCommand(m_manip::coralSensor1IsDetected),
        //new WaitUntilCommand(m_manip::coralSensor2IsDetected),
        new WaitUntilCommand(() -> !m_manip.coralSensor1IsDetected()),
        m_manip.NoRunRun(),
        m_Lights.blue()

        
    
    //new InstantCommand(m_manip::setIntake).repeatedly()
      // new RunCommand(m_manip::setIntake, m_manip),
      // new WaitUntilCommand (m_manip::coralSensor1IsNotDetected),
      // new InstantCommand(() -> m_manip.NoRunRun())
      //  new InstantCommand(m_manip::setIntake).repeatedly().until(m_manip::coralSensor1IsDetected),
        //new InstantCommand(m_manip::setHalfIntake).repeatedly().until(m_manip::coralSensor2IsDetected)
                //m_manip.HalfIntake().repeatedly().until(m_manip::coralSensor2IsDetected)
        //new WaitCommand(.5),
        //new WaitUntilCommand(m_manip::coralSensor1IsNotDetected),
       // m_manip.NoRunRun()
      // Run end commands at this point
    );

    addRequirements(m_manip);

    this.m_manip=m_manip;
  }
  
}