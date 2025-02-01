package frc.robot.subsystems;
import com.revrobotics.spark.*;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.function.Supplier;
import swervelib.encoders.SparkMaxAnalogEncoderSwerve;
import swervelib.encoders.SparkMaxEncoderSwerve;
import swervelib.encoders.SwerveAbsoluteEncoder;
import swervelib.parser.PIDFConfig;
import swervelib.telemetry.SwerveDriveTelemetry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import java.util.function.Supplier;
import swervelib.encoders.SwerveAbsoluteEncoder;
import swervelib.parser.PIDFConfig;
import swervelib.telemetry.SwerveDriveTelemetry;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.I2C;
import edu.wpi.first.wpilibj.util.Color;
import com.revrobotics.ColorSensorV3;

public class Manipulator extends SubsystemBase {
    SparkFlex rightmotor;
    SparkFlexConfig rightconfig;
    SparkFlex leftmotor;
    SparkFlexConfig leftconfig;
    RelativeEncoder enrider;
    RelativeEncoder lenroder;
    public boolean ismanipon = false;
    
    public Manipulator(){
        try{
            rightmotor = new SparkFlex(Constants.Manipulator.rightmotorchannel, MotorType.kBrushless);
            leftmotor = new SparkFlex(Constants.Manipulator.leftmotorchannel, MotorType.kBrushless);
            enrider = rightmotor.getEncoder();
            lenroder = leftmotor.getEncoder();

        } catch (RuntimeException ex) {
            DriverStation.reportError("Error instantiating manipulator: " + ex.getMessage(), true);
        }
    }

    public Command Intake(){
        return runOnce(
            ()-> {
            rightmotor.setVoltage(12*.2);
            leftmotor.setVoltage(-12*.2);
            ismanipon = true;});}
    public Command HalfIntake(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(12*.2/2);
                leftmotor.setVoltage(-12*.2/2);
                ismanipon=true;});}
    public Command TroughScore(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(12*.2);
                leftmotor.setVoltage(12*.2/2);
            });}
    public Command NoRunRun(){
        return runOnce(
            ()-> {
            rightmotor.setVoltage(0);
            leftmotor.setVoltage(0);
            ismanipon = false;});}
    public boolean getManipState(){
        return ismanipon;
    }
}
