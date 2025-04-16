package frc.robot.commands;
import frc.robot.subsystems.SwerveSubsystem;

import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;

public final class TagLeft extends Command {
  SwerveSubsystem  swerve;
  Command toExecute;
  Pose2d currentPose;
  PhotonTrackedTarget target;
  PhotonPipelineResult result;
  Pose2d robotOffset;
  public TagLeft(SwerveSubsystem swerve) {
    addRequirements(swerve);
 this.swerve=swerve;
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    currentPose = swerve.getPose();
    
    robotOffset = new Pose2d( 0,1,Rotation2d.fromDegrees(0));
    result = swerve.GetTagResults();
    if (result.hasTargets()){
        target = result.getBestTarget();
        robotOffset = new Pose2d(   target.getBestCameraToTarget().getX(),
                                    target.getBestCameraToTarget().getY(), 
                                    target.getBestCameraToTarget().getRotation().toRotation2d());
    }
    
    System.out.println("X:"+robotOffset.getX()+"Y:"+robotOffset.getY()+"rot:"+robotOffset.getRotation().getDegrees());
    toExecute = swerve.driveToPoseRobotRelative(robotOffset);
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
