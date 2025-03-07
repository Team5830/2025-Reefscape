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
        //new InstantCommand(m_manip::setIntake).repeatedly()
        new InstantCommand(m_manip::setIntake).repeatedly().onlyWhile(m_manip::coralSensor1IsNotDetected)
        //new InstantCommand(m_manip::setHalfIntake).repeatedly().until(m_manip::coralSensor2IsDetected)
                //m_manip.HalfIntake().repeatedly().until(m_manip::coralSensor2IsDetected)
        //new WaitCommand(.5),
        //new WaitUntilCommand(m_manip::coralSensor1IsNotDetected),
        //m_manip.NoRunRun()
      // Run end commands at this point
    );

    addRequirements(m_manip);

    this.m_manip=m_manip;
  }
  
}