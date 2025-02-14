// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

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
    public static final double wheelCircumferenceInches = wheelDiameterInches * Math.PI; // 12.5;
    public static final double driveGearRatio = 6.55; //Check Pinion: 10t, Central Gear: 42t:30t, Second Stage: 16t: total 6.72
    public static final double driveEncoderFactor = (wheelCircumferenceInches*2.54/100)/driveGearRatio; //Value used in JSON swerve config
    public static final double angleGearRatio = 13.37; 
  }
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }
  public static final class manipulator{
    public static final int rightmotorchannel = 11;
    public static final int leftmotorchannel = 12;
    public static final double manispeed = 12*.2;
    public static final int proximitysensorport = 0;
  }

  public static final class controller {
    public static final int xboxPort = 1;
    public static final int flyskyPort = 0;

    public static final double xRateLimit = 20;
    public static final double yRateLimit = 20;
    public static final double rotRateLimit = 2;
    public static final double LEFT_X_DEADBAND = 0.01;
    public static final double LEFT_Y_DEADBAND = 0.01;
    

    }

    public static class Elevator{
      public static final int rightmotor = 9;
      public static final int leftmotor = 10;
      public static final double softlimitlimit = 50;
      public static final double p = 0.1;
      public static final double i = 0.0;
      public static final double d = 0.0;
      public static final double trough = 24;//inches 
      public static final double LVL1 = 32;//inches 
      public static final double LeVL2 = 44;//inches
      public static final double LVel3 = 58;//inches
      public static final double intake = 23; //inchessssss
      public static final double start = 0;
      public static final int DigitalInput = 124;
  }
}

