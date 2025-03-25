package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Lights;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

public final class TroughScore extends SequentialCommandGroup {
 Manipulator manipul;
  public TroughScore(Manipulator manipul, Lights m_Lights) {
    super(
      //manipul.Shoot(),
      ///new WaitCommand(0.5),
      m_Lights.red(),
      manipul.Trough().repeatedly().withTimeout(2),
      //new WaitUntilCommand(()->!manipul.coralSensor2IsDetected()),
      manipul.NoRunRun(),
      m_Lights.blue()
      // Run end commands at this point
    );
    addRequirements(manipul);
 this.manipul=manipul;
  }
}


