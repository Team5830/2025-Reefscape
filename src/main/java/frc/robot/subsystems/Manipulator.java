package frc.robot.subsystems;
import com.revrobotics.spark.*;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.sim.SparkRelativeEncoderSim;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.wpilibj.DigitalInput;

import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import java.util.function.Supplier;
import swervelib.encoders.SparkMaxAnalogEncoderSwerve;
import swervelib.encoders.SparkMaxEncoderSwerve;
import swervelib.encoders.SwerveAbsoluteEncoder;
import swervelib.parser.PIDFConfig;
import swervelib.telemetry.SwerveDriveTelemetry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.I2C;
import edu.wpi.first.wpilibj.util.Color;
import com.revrobotics.ColorSensorV3;
import edu.wpi.first.wpilibj.RobotBase;

public class Manipulator extends SubsystemBase {
    SparkFlex rightmotor;
    SparkMaxConfig rightconfig;
    SparkFlex leftmotor;
    SparkMaxConfig leftconfig;
    RelativeEncoder enrider;
    RelativeEncoder lenroder;
    DigitalInput coralsensor1;
    Debouncer m_debouncer1;
    DigitalInput coralsensor2;
    Debouncer m_debouncer2;
    boolean ismanipon = false;
    double intakespeed = Constants.manipulator.intakespeed;
    double shootspeed = Constants.manipulator.shootspeed;
    
    public Manipulator(){
        try{
            rightmotor = new SparkFlex(Constants.manipulator.rightmotorchannel, MotorType.kBrushless);
            leftmotor = new SparkFlex(Constants.manipulator.leftmotorchannel, MotorType.kBrushless);
            rightconfig = new SparkMaxConfig();
            leftconfig = new SparkMaxConfig();
            rightconfig.idleMode(IdleMode.kBrake);
            leftconfig.idleMode(IdleMode.kBrake);
            rightconfig.smartCurrentLimit(35);
            leftconfig.smartCurrentLimit(35);
            var configret = rightmotor.configure(rightconfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
            if (REVLibError.kOk != configret){
                DriverStation.reportError("Failed to configure right manipulator motor " + configret, true);
            }
            configret = leftmotor.configure(leftconfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
            if (REVLibError.kOk != configret){
                DriverStation.reportError("Failed to configure left manipulator motor " + configret, true);
            }
            
            enrider = rightmotor.getEncoder();
            lenroder = leftmotor.getEncoder();
            coralsensor1 = new DigitalInput(Constants.manipulator.proximitysensorport1);
            m_debouncer1= new Debouncer(0.0125, Debouncer.DebounceType.kBoth);
            coralsensor2 = new DigitalInput(Constants.manipulator.proximitysensorport2);
            m_debouncer2= new Debouncer(0.0125, Debouncer.DebounceType.kBoth);
        } catch (RuntimeException ex) {
            DriverStation.reportError("Error instantiating manipulator: " + ex.getMessage(), true);
        }
    }

    public void setIntake(){
        rightmotor.setVoltage(intakespeed);
        leftmotor.setVoltage(-intakespeed);
        ismanipon = true;
      }


    public Command Intake(){
        return runOnce(
            ()-> {
            rightmotor.setVoltage(intakespeed);
            leftmotor.setVoltage(-intakespeed);
            ismanipon = true;
          });
      }
      public Command Shoot(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(shootspeed);
                leftmotor.setVoltage(-shootspeed);
            ismanipon = true;
          });
      }


      public void setHalfIntake(){
        rightmotor.setVoltage(intakespeed/2);
        leftmotor.setVoltage(-intakespeed/2);
        ismanipon=true;
      }
    
    public Command HalfIntake(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(intakespeed/2);
                leftmotor.setVoltage(-intakespeed/2);
                ismanipon=true;
              });
      }

    public Command Trough(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(3.2);
                leftmotor.setVoltage(-0.5);
                ismanipon = true;
              });
      }

    public Command NoRunRun(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(0);
                leftmotor.setVoltage(0);
                ismanipon = false;
                });
      }

    public Command ReverseManip(){
        return runOnce(
            ()-> {
              rightmotor.setVoltage(-intakespeed);
              leftmotor.setVoltage(intakespeed);
              ismanipon = true;
            });
      }

    public boolean getManipState(){
        return ismanipon;
    }

    public boolean coralSensor1IsDetected(){
       return m_debouncer1.calculate(!coralsensor1.get());
    }
   // public boolean coralSensorsAreNotDetected(){
     //   return coralSensor1IsNotDetected()&&coralSensor2IsNotDetected();
  //  }

    public boolean coralSensor1IsNotDetected(){
        return m_debouncer1.calculate(coralsensor1.get());
    }
    public boolean coralSensor2IsDetected(){
      return m_debouncer2.calculate(!coralsensor2.get());
   }

   public boolean coralSensor2IsNotDetected(){
       return m_debouncer2.calculate(coralsensor2.get());
   }
    @Override
    public void periodic() {
        SmartDashboard.putBoolean("Coral Sensor1",coralSensor1IsDetected());
        SmartDashboard.putBoolean("Coral Sensor2",coralSensor2IsDetected());
    }
}
