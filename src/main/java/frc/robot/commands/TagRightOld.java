package frc.robot.commands;
import frc.robot.subsystems.SwerveSubsystem;

import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.wpilibj2.command.Command;

public final class TagRightOld extends Command {
  SwerveSubsystem  swerve;
  Command toExecute;
  Pose2d currentPose;
  PhotonTrackedTarget target;
  Twist2d robotOffset;
  public TagRightOld(SwerveSubsystem swerve) {
    addRequirements(swerve);
 this.swerve=swerve;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    currentPose = swerve.getPose();
    System.out.println("X:"+currentPose.getX()+"Y:"+currentPose.getY()+"rot:"+currentPose.getRotation().getDegrees());
    //target = swerve.GetTargetTag();
    robotOffset = new Twist2d(0.0,-1.165,0);
    /*  if (!target.equals(new PhotonTrackedTarget())){
       robotOffset = new Twist2d(target.getBestCameraToTarget().getX() -0.1,
                                target.getBestCameraToTarget().getY() -0.165,
                                target.getBestCameraToTarget().getRotation().toRotation2d().minus(Rotation2d.k180deg).getRadians());
    }*/
    //System.out.println("X:"+robotOffset.dx+"Y:"+robotOffset.dy+"rot:"+robotOffset.dtheta*(180/Math.PI));
    System.out.println("X:"+currentPose.exp(robotOffset).getX()+"Y:"+currentPose.exp(robotOffset).getY()+"rot:"+currentPose.exp(robotOffset).getRotation().getDegrees());

    toExecute = swerve.driveToPoseRobotRelative(currentPose.exp(robotOffset));
    toExecute.schedule();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    var cpose = swerve.getPose();
    System.out.println("X:"+cpose.getX()+"Y:"+cpose.getY()+"rot:"+cpose.getRotation().getDegrees());
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    toExecute.cancel();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return toExecute.isFinished();
  }
}
