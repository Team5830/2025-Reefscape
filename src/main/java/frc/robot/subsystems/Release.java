
// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase; 
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;

public class Release extends SubsystemBase {
    Servo tray_servo;
    public DigitalInput coralSensor;
    private Debouncer m_debounce; 
  public Release() {
    coralSensor = new DigitalInput(0);
    m_debounce = new Debouncer(0.1, Debouncer.DebounceType.kBoth);
    tray_servo = new Servo(1);
    tray_servo.setBoundsMicroseconds(2000, 1800, 1500, 1200, 1000);
  }

  public boolean coralDetected(){

    return m_debounce.calculate(!coralSensor.get());
  }
  public Command Extend(){
    return runOnce( 
        () -> {
            tray_servo.setSpeed(1.0);
        } );
  }

  public Command Position(double percent){
    var speed = percent*(0.82);
    return runOnce( 
        () -> {
            tray_servo.setSpeed(speed);
        } );
  }

  public Command Retract(){
    return runOnce( 
        () -> {
            tray_servo.setSpeed(-1.0);
        } );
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

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putBoolean("Coral", coralDetected() );
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
