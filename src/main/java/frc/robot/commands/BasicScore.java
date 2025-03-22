package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.Lights;


public final class BasicScore extends SequentialCommandGroup {
 Manipulator manip;
  public BasicScore(Manipulator manip, Lights m_Lights) {
    super(
      m_Lights.rainbow(), 
      manip.Shoot(),
      new WaitCommand(1),
      //new WaitUntilCommand(manip::coralSensor2IsNotDetected),
      manip.NoRunRun(),
      m_Lights.blue
      ()
      // Run end commands at this point
    );

    addRequirements(manip);
 this.manip=manip;
  }
}
