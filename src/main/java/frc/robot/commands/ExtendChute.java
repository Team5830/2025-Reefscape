package frc.robot.commands;
import frc.robot.Constants.vision.Pneumatics;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

public class ExtendChute extends SequentialCommandGroup {
    frc.robot.subsystems.Pneumatics m_Pneumatics;

    public ExtendChute(frc.robot.subsystems.Pneumatics m_Pneumatics){
      super(
        new InstantCommand(m_Pneumatics::setDoubleForward1),
        new WaitCommand(.5),
        new InstantCommand(m_Pneumatics::setDoubleOFF1));
        addRequirements(m_Pneumatics);

        this.m_Pneumatics=m_Pneumatics;}
        @Override
        public boolean runsWhenDisabled() {
            return false;
        }
}
