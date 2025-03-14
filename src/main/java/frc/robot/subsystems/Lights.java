package frc.robot.subsystems;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Velocity;
import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj.LEDPattern.GradientType;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard; 

public class Lights extends SubsystemBase {
    AddressableLED m_led  = new AddressableLED(0);
    LEDPattern m_scrollingRainbow;
     // Reuse buffer
    // Default to a length of 60, start empty output
    // Length is expensive to set, so only set it once, then just update data
    AddressableLEDBuffer m_ledBuffer = new AddressableLEDBuffer(150);
    public Lights() {
        m_led.setLength(m_ledBuffer.getLength());
    }

    public Command red(){       
        return runOnce(
            () -> {
            // Create an LED pattern that sets the entire strip to solid red
            LEDPattern red = LEDPattern.solid(Color.kGreen);
            // Apply the LED pattern to the data buffer
            red.applyTo(m_ledBuffer);
            // Write the data to the LED strip
            m_led.setData(m_ledBuffer);
            m_led.start();
            System.out.println("Red light command");
            });
        }

        //public Command rainbow(){       
          //  return runOnce(
            //    () -> {
                 //   Distance LED_SPACING = Meters.of(1.0 / 60);
                 //   LEDPattern m_rainbow = LEDPattern.rainbow(255, 128);
                // Create an LED pattern that sets the entire strip to solid red
              //  LEDPattern m_scrollingRainbow =
              //  m_rainbow.scrollAtAbsoluteSpeed(MetersPerSecond.of(1), LED_SPACING);
                // Apply the LED pattern to the data buffer
                // Update the buffer with the rainbow animation
    
  //  m_led.start();
  

     //           System.out.println("Rainbow light command");
     //           });
     //       }

            @Override
    public void periodic() {
            Distance LED_SPACING = Meters.of(15.0 / 150);
            LEDPattern m_rainbow = LEDPattern.rainbow(255, 10);
        // Create an LED pattern that sets the entire strip to solid red
        LEDPattern m_scrollingRainbow =
        m_rainbow.scrollAtAbsoluteSpeed(MetersPerSecond.of(10), LED_SPACING);
        // Apply the LED pattern to the data buffer
        // Update the buffer with the rainbow animation

m_led.start();


        m_scrollingRainbow.applyTo(m_ledBuffer);
        // Set the LEDs
        m_led.setData(m_ledBuffer);
    }
 
    public Command blue(){       
        return runOnce(
            () -> {
            // Create an LED pattern that sets the entire strip to solid blue
            LEDPattern red = LEDPattern.solid(Color.kBlue);
            // Apply the LED pattern to the data buffer
            red.applyTo(m_ledBuffer);
            // Write the data to the LED strip
            m_led.setData(m_ledBuffer);
            m_led.start();
            });
        }

    public Command green(){       
        return runOnce(
            () -> {
            // Create an LED pattern that sets the entire strip to solid green
            LEDPattern red = LEDPattern.solid(Color.kRed);
            // Apply the LED pattern to the data buffer
            red.applyTo(m_ledBuffer);
            // Write the data to the LED strip
            m_led.setData(m_ledBuffer);
            m_led.start();
            });
        }

        public Command pbar(int count){       
            return runOnce(
                () -> {
                // Create an LED pattern that displays a black-and-white mask that displays the current height of an elevator
                // mechanism. This can be combined with other patterns to change the displayed color to something other than white.
                LEDPattern pattern = LEDPattern.progressMaskLayer(() -> count / 10);
                
                // Apply the LED pattern to the data buffer
                pattern.applyTo(m_ledBuffer);

                // Write the data to the LED strip
                m_led.setData(m_ledBuffer);
  
                });
            }
        
        public Command gradient(){
            return runOnce(
                () -> {
                    // Create an LED pattern that displays a red-to-blue gradient.
                    // The LED strip will be red at one end and blue at the other.
                    LEDPattern gradient = LEDPattern.gradient(LEDPattern.GradientType.kDiscontinuous, Color.kRed, Color.kBlue);

                    // Apply the LED pattern to the data buffer
                    gradient.applyTo(m_ledBuffer);

                    // Write the data to the LED strip
                    m_led.setData(m_ledBuffer);
                }
            );}
}

    
