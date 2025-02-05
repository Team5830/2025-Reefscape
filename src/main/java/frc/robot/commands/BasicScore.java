package frc.robot.commands;
import frc.robot.subsystems.Manipulator;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;

public final class BasicScore extends SequentialCommandGroup {
 Manipulator manip;
  public BasicScore(Manipulator manip) {
    super(
      new InstantCommand(manip::Intake),
      new WaitCommand(1),
      new WaitUntilCommand(manip::coralSensorIsNotDetected).withTimeout(2),
      new WaitCommand(0.5),
      new InstantCommand(manip::NoRunRun)
      // Run end commands at this point
    );

    addRequirements(manip);
 this.manip=manip;
  }
}
