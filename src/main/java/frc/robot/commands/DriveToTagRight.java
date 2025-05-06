package frc.robot.commands;
import frc.robot.subsystems.SwerveSubsystem;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;

public final class DriveToTagRight extends Command {
    SwerveSubsystem swerve;
    Command toExecute;
    Pose2d currentPose;
    PhotonTrackedTarget target;
    PhotonPipelineResult result;
    Pose2d robotOffset;
    public DriveToTagRight(SwerveSubsystem swerve){
        addRequirements(swerve);
        this.swerve=swerve;
    }
    @Override
    public void initialize(){
        currentPose = swerve.getPose();
        robotOffset = new Pose2d(0,1,Rotation2d.fromDegrees(0));
        result = swerve.GetTagResults();
        if(result.hasTargets()){
            target = result.getBestTarget();
            robotOffset =  new Pose2d(target.getBestCameraToTarget().getX()-.18,target.getBestCameraToTarget().getY()-.055,target.getBestCameraToTarget().getRotation().toRotation2d().minus(Rotation2d.fromDegrees(180)));
        }
        System.out.println("X"+robotOffset.getX()+"Y"+robotOffset.getY()+"rot"+robotOffset.getRotation().getDegrees());
        toExecute = swerve.driveToPoseRobotRelative(robotOffset);
        toExecute.schedule();
    }
    @Override
    public void execute(){
        var cpose = swerve.getPose();
        System.out.println("X"+cpose.getX()+"Y"+cpose.getY()+"rot"+cpose.getRotation().getDegrees());
    }
    @Override
    public void end(boolean interrupted){

        toExecute.cancel();
    }
    @Override
    public boolean isFinished(){
        var cpose = swerve.getPose();
        //if ((cpose.getX()-robotOffset.getX()<0.5) && (cpose.getY()-robotOffset.getY()<0.5)){
          //  return true;
        //}
        //return false;
        return toExecute.isFinished();
    }
}