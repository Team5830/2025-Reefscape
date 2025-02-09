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
import edu.wpi.first.wpilibj.DigitalInput;
import com.revrobotics.spark.SparkMax;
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
import com.revrobotics.spark.SparkFlex;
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

//Example Code for color sensor 
/**
   * Change the I2C port below to match the connection of your color sensor
   */
  //private final I2C.Port i2cPort = I2C.Port.kOnboard;

  /**
   * A Rev Color Sensor V3 object is constructed with an I2C port as a 
   * parameter. The device will be automatically initialized with default 
   * parameters.
   */
  //private final ColorSensorV3 m_colorSensor = new ColorSensorV3(i2cPort);

  /**
   * A Rev Color Match object is used to register and detect known colors. This can 
   * be calibrated ahead of time or during operation.
   * 
   * This object uses a simple euclidian distance to estimate the closest match
   * with given confidence range.
   */
  //private final ColorMatch m_colorMatcher = new ColorMatch();

  /**
   * Note: Any example colors should be calibrated as the user needs, these
   * are here as a basic example.
   */
  /*
  private final Color kBlueTarget = new Color(0.143, 0.427, 0.429);
  private final Color kGreenTarget = new Color(0.197, 0.561, 0.240);
  private final Color kRedTarget = new Color(0.561, 0.232, 0.114);
  private final Color kYellowTarget = new Color(0.361, 0.524, 0.113);

  @Override
  public void robotInit() {
    m_colorMatcher.addColorMatch(kBlueTarget);
    m_colorMatcher.addColorMatch(kGreenTarget);
    m_colorMatcher.addColorMatch(kRedTarget);
    m_colorMatcher.addColorMatch(kYellowTarget);    
  }
 */

  //@Override
  //public void robotPeriodic() {
    /**
     * The method GetColor() returns a normalized color value from the sensor and can be
     * useful if outputting the color to an RGB LED or similar. To
     * read the raw color, use GetRawColor().
     * 
     * The color sensor works best when within a few inches from an object in
     * well lit conditions (the built in LED is a big help here!). The farther
     * an object is the more light from the surroundings will bleed into the 
     * measurements and make it difficult to accurately determine its color.
     */
    //Color detectedColor = m_colorSensor.getColor();

    /**
     * Run the color match algorithm on our detected color
     */
    //String colorString;
    //ColorMatchResult match = m_colorMatcher.matchClosestColor(detectedColor);
    /* 
    if (match.color == kBlueTarget) {
      colorString = "Blue";
    } else if (match.color == kRedTarget) {
      colorString = "Red";
    } else if (match.color == kGreenTarget) {
      colorString = "Green";
    } else if (match.color == kYellowTarget) {
      colorString = "Yellow";
    } else {
      colorString = "Unknown";
    }
    */

public class Manipulator extends SubsystemBase {
    SparkFlex rightmotor;
    SparkFlexConfig rightconfig;
    SparkFlex leftmotor;
    SparkFlexConfig leftconfig;
    RelativeEncoder enrider;
    RelativeEncoder lenroder;
    DigitalInput coralsensor1;
    Debouncer m_debouncer1;
    DigitalInput coralsensor2;
    Debouncer m_debouncer2;
    boolean ismanipon = false;
    double manispeed = Constants.manipulator.manispeed;
    
    public Manipulator(){
        try{
            rightmotor = new SparkFlex(Constants.manipulator.rightmotorchannel, MotorType.kBrushless);
            leftmotor = new SparkFlex(Constants.manipulator.leftmotorchannel, MotorType.kBrushless);
            enrider = rightmotor.getEncoder();
            lenroder = leftmotor.getEncoder();
            coralsensor1 = new DigitalInput(Constants.manipulator.proximitysensorport1);
            m_debouncer1= new Debouncer(0.1, Debouncer.DebounceType.kBoth);
            coralsensor2 = new DigitalInput(Constants.manipulator.proximitysensorport2);
            m_debouncer2= new Debouncer(0.1, Debouncer.DebounceType.kBoth);
        } catch (RuntimeException ex) {
            DriverStation.reportError("Error instantiating manipulator: " + ex.getMessage(), true);
        }
    }

    public Command Intake(){
        return runOnce(
            ()-> {
            rightmotor.setVoltage(manispeed);
            leftmotor.setVoltage(-manispeed);
            ismanipon = true;
          });
      }
    
    public Command HalfIntake(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(manispeed/2);
                leftmotor.setVoltage(-manispeed/2);
                ismanipon=true;
              });
      }

    public Command TroughScore(){
        return runOnce(
            ()-> {
                rightmotor.setVoltage(manispeed);
                leftmotor.setVoltage(manispeed/2);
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
              rightmotor.setVoltage(-manispeed);
              leftmotor.setVoltage(manispeed);
              ismanipon = true;
            });
      }

    public boolean getManipState(){
        return ismanipon;
    }

    public boolean coralSensor1IsDetected(){
       return m_debouncer1.calculate(!coralsensor1.get());
    }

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
