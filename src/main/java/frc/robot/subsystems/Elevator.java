// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
import frc.robot.Constants;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;

import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.hardware.jni.HardwareJNI.Context;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLimitSwitch;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.EncoderConfig;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import com.revrobotics.spark.SparkClosedLoopController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.DigitalInput;

 
public class Elevator extends SubsystemBase {
  /** Creates a new ExampleSubsystem. */
 
    private SparkMax rightmotor;
    private SparkMax leftmotor;
    private SparkMaxConfig leftmotorConfig;
    private SparkMaxConfig rightmotorConfig;
    private SparkLimitSwitch forwardLimitSwitch;
    private SparkLimitSwitch reverseLimitSwitch;
    private RelativeEncoder encoder;
    private SparkClosedLoopController RightmotorController;
    private EncoderConfig encoderconfig;
    private DigitalInput limitsensor;
    private final ElevatorFeedforward m_feedforward = new ElevatorFeedforward(Constants.Elevator.feedforwardKs, Constants.Elevator.feedforwardKv, Constants.Elevator.feedforwardKg);
    private double lastApplied=0.0;
    public Elevator  () {
      try{
        limitsensor = new DigitalInput(Constants.Elevator.DigitalInput);
        rightmotor = new SparkMax(Constants.Elevator.rightmotor, MotorType.kBrushless);
        leftmotor = new SparkMax(Constants.Elevator.leftmotor, MotorType.kBrushless);
        forwardLimitSwitch = rightmotor.getForwardLimitSwitch();
        reverseLimitSwitch = rightmotor.getReverseLimitSwitch();
        encoder = rightmotor.getEncoder();
        //encoderconfig = new EncoderConfig();
        //rightmotorConfig.encoder.apply(encoderconfig);
        double ConversionFactor = 1.2;
        //encoder.setPositionConversionFactor(ConversionFactor);
        //encoderconfig.positionConversionFactor(ConversionFactor);
        

        rightmotorConfig = new SparkMaxConfig();
        rightmotorConfig.inverted(true);
        rightmotorConfig.encoder.positionConversionFactor(ConversionFactor);

        leftmotorConfig = new SparkMaxConfig();
                
        // Set the idle mode to brake to stop immediately when reaching a limit
        rightmotorConfig.idleMode(IdleMode.kBrake);
        leftmotorConfig.idleMode(IdleMode.kBrake);
        leftmotorConfig.follow(Constants.Elevator.rightmotor,true);


        // Enable limit switches to stop the motor when they are closed
        rightmotorConfig.limitSwitch
            .forwardLimitSwitchType(Type.kNormallyOpen)
            .forwardLimitSwitchEnabled(true)
            .reverseLimitSwitchType(Type.kNormallyOpen)
            .reverseLimitSwitchEnabled(true);

        // Set the soft limits to stop the motor at -50 and 50 rotations
        rightmotorConfig.softLimit
            .forwardSoftLimit(Constants.Elevator.ForwardLimit)
            .forwardSoftLimitEnabled(true)
            .reverseSoftLimit(Constants.Elevator.ReverseLimit)
            .reverseSoftLimitEnabled(true);

            rightmotorConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            // Set PID values for position control. We don't need to pass a closed loop
            // slot, as it will default to slot 0.
            .p(Constants.Elevator.p)
            .i(Constants.Elevator.i)
            .d(Constants.Elevator.d)
            .outputRange(-1, 1);

        rightmotorConfig.smartCurrentLimit(20);
        /*
        * Apply the configuration to the SPARK MAX.
        *
        * kResetSafeParameters is used to get the SPARK MAX to a known state. This
        * is useful in case the SPARK MAX is replaced.
        *
        * kPersistParameters is used to ensure the configuration is not lost when
        * the SPARK MAX loses power. This is useful for power cycles that may occur
        * mid-operation.
        */
        var configret = rightmotor.configure(rightmotorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        if (REVLibError.kOk != configret){
          DriverStation.reportError("Failed to configure elevator motor " + configret, true);
        }
        configret = leftmotor.configure(leftmotorConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        if (REVLibError.kOk != configret){
          DriverStation.reportError("Failed to configure elevator motor " + configret, true);
        }
        
        RightmotorController = rightmotor.getClosedLoopController();
        // Reset the position to 0 to start within the range of the soft limits
        encoder.setPosition(0);

      } catch (RuntimeException ex) {DriverStation.reportError("Error instantiating elevator: " + ex.getMessage(), true);}

    }
public void reset(){
  //forwardLimitSwitch = rightmotor.getForwardLimitSwitch();
  reverseLimitSwitch = rightmotor.getReverseLimitSwitch();
  double init_height = 0.0;
  while (!reverseLimitSwitch.isPressed()){
    init_height = init_height - 0.5;
    move(init_height);
  }
  encoder.setPosition(0);
}


public void move(double height) {
    // var feedforward = m_feedforward.calculate(Rotation2d.fromDegrees(degrees+90).getRadians(), 0);
    //RightmotorController.setFF(feedforward);
    double feedforward = m_feedforward.calculate(height);
    RightmotorController.setReference(height, ControlType.kPosition, ClosedLoopSlot.kSlot0, feedforward);
    //RightmotorController.setReference(height, ControlType.kPosition);
    DriverStation.reportWarning(String.format("Elevator Height %f", encoder.getPosition()), false);
  }
  public Command Trough(){
    return runOnce(
        ()-> {
          move(Constants.Elevator.trough);
      });
      
  }

  public Command LVL1(){
    return runOnce(
        ()-> {
          move(Constants.Elevator.LVL1);
      });
    }

      public Command LVL2(){
        return runOnce(
            ()-> {
              move(Constants.Elevator.LeVL2);
          });
        }

          public Command LVL3(){
            return runOnce(
                ()-> {
                  move(Constants.Elevator.LVel3);
              });
            }

            public Command Intake(){
              return runOnce(
                  ()-> {
                    move(Constants.Elevator.intake);
                });
              }
              public Command start(){
                return runOnce(
                    ()-> {
                      move(Constants.Elevator.start);
                  });
                }
              /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  
  public Command setVoltage(DoubleSupplier apply) {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          lastApplied = apply.getAsDouble();
          rightmotor.setVoltage(lastApplied);
        });
  }


  @Override
  public void periodic() {
    SmartDashboard.putNumber("Elevator",encoder.getPosition());
    SmartDashboard.putNumber("Elevator current",rightmotor.getOutputCurrent());
    SmartDashboard.putNumber("Applied Elevator Voltage", lastApplied);
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }

}
