// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final class DriveTrain {
    public static final double maxSpeed = 3.0; // 4 meters per second
    public static final double wheelDiameterInches = 4.0;
    public static final double maxAcceleration = 1.0;
    public static final double maxAngularVelocity = 15; // revolutions per second
    public static final double maxAngularAcceleration = 20;
    public static final double wheelCircumferenceInches = wheelDiameterInches * Math.PI; // 12.5;
    public static final double driveGearRatio = 6.55; //Check Pinion: 10t, Central Gear: 42t:30t, Second Stage: 16t: total 6.72
    public static final double driveEncoderFactor = (wheelCircumferenceInches*2.54/100)/driveGearRatio; //Value used in JSON swerve config
    public static final double angleGearRatio = 13.37; 
    // //PIDS
    // public static final double driveControllerKp = 0.03;
    // public static final double driveControllerKi = 0;
    // public static final double driveControllerKd = 0.03;
    // public static final double turnControllerKp = .04;
    // public static final double turnControllerKi = 0;
    // public static final double turnControllerKd = 0.002;
  }
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
  public static final class manipulator{
    public static final int rightmotorchannel = 11;
    public static final int leftmotorchannel = 12;
    public static final double intakespeed = .85;//6*.2;
    public static final double shootspeed = 4.0; //1.2;
    public static final int proximitysensorport1 = 0;
    public static final int proximitysensorport2 = 1;
  }

  public static final class controller {
    public static final int xboxPort1 = 0;
    public static final int xboxPort2 = 1;
  

    public static final double xRateLimit = 20;
    public static final double yRateLimit = 20;
    public static final double rotRateLimit = 2;
    public static final double LEFT_X_DEADBAND = 0.01;
    public static final double LEFT_Y_DEADBAND = 0.01;
    

    }
    
    public static final class Algae{
      public static final int algotorPort = 9;
      public static final double p = 0.005;
      public static final double i = 0;
      public static final double d = 0;
      public static final double ForwardLimit = 130;
      public static final double ReverseLimit = 0;
      public static final double down = 130;
      public static final double up = 35;
      public static final double start = 0;
    }

    public static class Elevator{
      public static final int rightmotor = 14;
      public static final int leftmotor = 17;
      public static final double ForwardLimit = 50.7;
      public static final double ReverseLimit = 0.0;
      public static final double p = 0.03;
      public static final double i = 0.00001;
      public static final double d = .05;
      public static final double trough = 0;//inches 
      public static final double LVL1 = 10.5;//inches 
      public static final double LeVL2 = 25;//inches
      public static final double LVel3 = 51.5;//inches
      public static final double intake = 5; //inchessssss
      public static final double start = 0;
      public static final int DigitalInput = 3;
    
  }
  public static final class vision {
    // Constants such as camera and target height stored. Change per robot and goal!
    public static final double CAMERA_HEIGHT_METERS = Units.inchesToMeters(22);

    // Angle between horizontal and the camera.
    public static final double CAMERA_PITCH_RADIANS = Units.degreesToRadians(25);

    // How far from the target we want to be
    public static final double goalRangeMeters = Units.feetToMeters(10);

    public static final double linearP = 2;
    public static final double linearI = 0.0;
    public static final double linearD = 0.05;

    public static final double angularP = 1.84;
    public static final double angularI = 0.08;
    public static final double angularD = 0.1;

    public static final double speakerAimCloseRange = Units.feetToMeters(3.5);
    public static final double speakerAimCloseAngle = -54;
    public static final double speakerAimFarRange = Units.feetToMeters(9);
    public static final double speakerAimFarAngle = -37;

    public static class Pneumatics {

    }
  }
}