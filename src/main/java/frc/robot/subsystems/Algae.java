package frc.robot.subsystems;
import com.revrobotics.spark.*;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import edu.wpi.first.wpilibj2.command.Command;

public class Algae extends SubsystemBase {
    private SparkMax algotor;
    private RelativeEncoder encogae;
    private SparkMaxConfig algaenfig;
    private double targae;
    private double P,I,D;
    private SparkClosedLoopController algentroller;

public Algae (){
    try{
        algotor = new SparkMax(Constants.Algae.algotorPort, MotorType.kBrushless);
        encogae = algotor.getEncoder();
        double ConversionFactor = 30;
        algaenfig = new SparkMaxConfig();
        algaenfig.inverted(false);
        algaenfig.encoder.positionConversionFactor(ConversionFactor);
        algaenfig.idleMode(IdleMode.kBrake);
        algaenfig.softLimit
        .forwardSoftLimit(Constants.Algae.ForwardLimit)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(Constants.Algae.ReverseLimit)
        .reverseSoftLimitEnabled(true);
        algaenfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)    
            .p(Constants.Algae.p)
            .i(Constants.Algae.i)
            .d(Constants.Algae.d)
            .outputRange(-1, 1);
        var configret = algotor.configure(algaenfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        if (REVLibError.kOk != configret){
          DriverStation.reportError("Failed to configure algae motor " + configret, true);
        }
          algentroller = algotor.getClosedLoopController();
         
    }catch (RuntimeException ex) {DriverStation.reportError("Error instantiating algae: " + ex.getMessage(), true);}
encogae.setPosition(0);
move(0);} 
public void move(double angle) {
      // var feedforward = m_feedforward.calculate(Rotation2d.fromDegrees(degrees+90).getRadians(), 0);
    //RightmotorController.setFF(feedforward);
    algentroller.setReference(angle, ControlType.kPosition);
    DriverStation.reportWarning(String.format("Algae Angle %f", encogae.getPosition()), false);
  }
  public Command down(){return runOnce(()-> {move(Constants.Algae.down);});}
  public Command up(){return runOnce(()-> {move(Constants.Algae.up);});}
  public Command start(){return runOnce(()-> {move(Constants.Algae.start);});}
@Override
  public void periodic() {
    SmartDashboard.putNumber("Arm",encogae.getPosition());
    SmartDashboard.putNumber("Arm current",algotor.getOutputCurrent());
    // This method will be called once per scheduler run
  
}
}