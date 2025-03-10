package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

public final class TroughScore extends SequentialCommandGroup {
 Manipulator manipul;
  public TroughScore(Manipulator manipul) {
    super(
      //manipul.Shoot(),
      ///new WaitCommand(0.5),
      manipul.Trough(),
      new WaitCommand(3),
      manipul.NoRunRun()
      // Run end commands at this point
    );
    addRequirements(manipul);
 this.manipul=manipul;
  }
}


