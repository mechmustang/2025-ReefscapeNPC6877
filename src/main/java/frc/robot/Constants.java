// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;


import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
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
  public static class RobotConstants {
    public static final double kTrackWidthInches = 24;
    public static final double kWheelBaseInches = 24;
    public static final double kTrackWidthMeters = Units.inchesToMeters(kTrackWidthInches);
    public static final double kWheelBaseMeters = Units.inchesToMeters(kWheelBaseInches);
    public static final String kCodeVersion = "3-28-830"; //
  }

  public static class OperatorConstants {
    public static final int kDriverJoystickPort = 0;
    public static final int kControlJoystickPort = 1;

    public static final double kDrivingDeadband = 0.2;
    public static final double kRotatingDeadband = 0.2; 
    public static final double kElevatorDeadband = 0.2;
    public static final double kPivotDeadband = 0.2;

    public static class DrivingJoystick {  // X Setting on Controller
      public static final int kForwardBackwardAxis = 1;
      public static final int kLeftRightAxis = 0;
      public static final int kCCWRotationAxis = 4;
      public static final int kClimbingUpAxis = 2; // change this button binding
      public static final int kClimbingDownAxis = 3; // change this button binding

      // Buttons for Driving Swerve Command
      public static final int kRobotOrientedFinesseButton = 6;  // 6 is right bumper
      public static final int kXStanceButton = 4;
      public static final int kResetGyroButton = 2;      // B button
      public static final int kFieldOrientedFinesseButton = 5;        // Left Bumper;
      
      // THESE are not currently active -- they are for Heading Controlled Code
      public static final int kResetPoseButton = 3;      // X button 
      public static final int kReefHeadingButton = 5;    // Left Bumper
   
    }

    public static class ControlJoystick {  // X Setting...  
      public static final int elevatorUpDownAxis = 1;   // LEFT joystick y
      public static final int kPivotUpDownAxis = 5;     // Right joystick y
      public static final int kIntakeAxis = 2;          // 
      public static final int kEjectAxis = 3;

      public static final int kEjectButton = 6;         // right bump
      public static final int kIntakeButton = 5;        // left bump    

      public static final int goToGroundButton = 7;  
      public static final int goToSourceButton = 2;
      public static final int goToTroughButton = 1;   
      public static final int goToLevelTwoButton = 3;    
      public static final int goToLevelThreeButton = 4;

      public static final int kClimbingUpButton = 5;
      public static final int kClimbingDownButton = 6;
      public static final int toggleSafeElevatorMode = 9; 
    }
  }

  public static class SwerveConstants {
    // Common Swerve Module Values
    public static final double kMaxSpeedMetersPerSecond = 6; // This value must be determined - 4.5 meters per second is a guess. 
    public static final double kMaxSpeedLimitMetersPerSecond = 6;
    public static final double kMaxRotationalSpeedLimitRadiansPerSecond = 6; // used to be 15
    public static final double kMaxLinearAcceleration = 9;
    public static final double kMaxRotationalAcceleration = 12;
    public static final double kFinesseMaxSpeedLimitMetersPerSecond = 2;
    public static final double kFinnesseMaxRotationalSpeedLimitRadiansPerSecond = 2;
    public static final int kPigeon2Gyro = 20;
    
      // Tuning Values:
        public static final double kTurningMotorKP = 0.2;   
        public static final double kTurningMotorKI = 0;
        public static final double kTurningMotorKD = 0;
        public static final double kDrivingMotorKP = 0.2;
        public static final double kDrivingMotorkI = 0;
        public static final double kDrivingMotorkD = 0;
        public static final double kAutoKpX = 4;
        public static final double kAutoKpY = 4;
        public static final double kAutoKpTheta = 0.3;
        
    // https://www.swervedrivespecialties.com/products/mk4i-swerve-module
    public static final double kDrivingMotorsGearRatio = 6.75;
    public static final double kTurningMotorsGearRatio = 150.0 / 7.0;
    public static final double kWheelDiameterInches = 4.0;
     
    public static final double kDrivingMotorsPositionConversionFactor = Units.inchesToMeters(kWheelDiameterInches) * Math.PI / kDrivingMotorsGearRatio;
    public static final double kDrivingMotorsVelocityConversionFactor = kDrivingMotorsPositionConversionFactor / 60.0;
    public static final double kTurningMotorPositionConversionFactor = Units.rotationsToRadians(1 / kTurningMotorsGearRatio);
    public static final double kTurningMotorVelocityConversionFactor = kTurningMotorPositionConversionFactor / 60.0;
   


    // Swerve Module Specfic Values
    public static class FrontLeft {
      public static final int kDrivingMotorCanID = 10;
      public static final int kTurningMotorCanID = 11;
      public static final int kAbsoluteAngleEncoderCanID = 12;
      public static final String kModuleName = "FrontLeft"; 
      public static final Translation2d kLocation = 
        new Translation2d(RobotConstants.kTrackWidthMeters / 2.0, 
                          RobotConstants.kWheelBaseMeters / 2.0);
      public static final Rotation2d kAngleEncoderOffsetRadians = new Rotation2d(Units.degreesToRadians(0));
      public static final boolean kDrivingMotorReversed = false;
    
    }

    public static class FrontRight {
      public static final int kDrivingMotorCanID = 4;
      public static final int kTurningMotorCanID = 5;
      public static final int kAbsoluteAngleEncoderCanID = 15;
      public static final Rotation2d kAngleEncoderOffsetRadians = new Rotation2d(Units.degreesToRadians(0));
      public static final String kModuleName = "FrontRight"; 
      public static final boolean kDrivingMotorReversed = false;
      public static final Translation2d kLocation = 
        new Translation2d(RobotConstants.kTrackWidthMeters / 2.0, 
                          -RobotConstants.kWheelBaseMeters / 2.0);

    }
    public static class BackLeft {
      public static final int kDrivingMotorCanID = 8;
      public static final int kTurningMotorCanID = 9;
      public static final int kAbsoluteAngleEncoderCanID = 13;
      public static final Rotation2d kAngleEncoderOffsetRadians = new Rotation2d(Units.degreesToRadians(0.87));
      public static final String kModuleName = "BackLeft"; 
      public static final boolean kDrivingMotorReversed = false;
      public static final Translation2d kLocation = 
        new Translation2d(-RobotConstants.kTrackWidthMeters / 2.0, 
                          RobotConstants.kWheelBaseMeters / 2.0);

    }
    public static class BackRight {
      public static final int kDrivingMotorCanID = 6;
      public static final int kTurningMotorCanID = 7;
      public static final int kAbsoluteAngleEncoderCanID = 14;
      public static final Rotation2d kAngleEncoderOffsetRadians = new Rotation2d(Units.degreesToRadians(0));
      public static final String kModuleName = "BackRight"; 
      public static final boolean kDrivingMotorReversed = false;
      public static final Translation2d kLocation = 
        new Translation2d(-RobotConstants.kTrackWidthMeters / 2.0, 
                          -RobotConstants.kWheelBaseMeters / 2.0);}
    
  };

  public static class Intake {
    public static final int kIntakePivotMotorCanID = 51;
    public static final int kintakeMotorCanID = 56;
    public static final double kIntakeSpeed = 0.60;
    public static final double kEjectSpeed = -.40;
    public static final double kPivotMaxSpeed = 0.5;
    public static final double kDegreesVelocityCoversion = 360 / 100.0;
    public static final double kDegreesPerRotationConversion = 360 / 100.0;
    public static final double kIntakeKp = 0.1;
    public static final double kIntakeKi = 0;
    public static final double kIntakeKd = 0;
    public static final double kFeedFoward = 0.00;  //Used to be 0.01
    public static final double kIntakeMaxAutomousSpeed = 0.5;
    public static final double kIntakeMinAutomousSpeed = -0.3;
    public static final double kGroundLevelAngle = 90;
    public static final double kTroughAngle = 15;
    public static final double kSourceAngle = 10;     
    public static final double kLevelThreeAngle = 53.6; // Score level one coral unknwon angle...
    public static final double kLevelTwoAngle = 53.6;   // Score level two coral unknown angle...
    public static final boolean kInvertedMovement = true;      // Used to invert the intake arm movement (currently non-functional) 
  }


  public static class Elevator {
    public static final int kElevatorMotorCanID = 53;
    public static final double kElevatorMaxSpeed = 0.4;  // Used to be .2
    public static final double kElevatorMaxAutomousSpeed = 0.3; 
    public static final double kElevatorMinAutomousSpeed = -0.3;
    public static final double kInchesPerRotationConversion = 0.4972;  // 1.0/2.643; 
    public static final double kInchesVelocityCoversion = 0.4972;      // 1.0/2.643; 
    public static final double kElevatorKP = 0.1; 
    public static final double kElevatorKI = 0;
    public static final double kElevatorKD = 0;
    public static final double kElevatorFF = 0.00; //Used to be 0.01
    public static final double kElevatorMINHEIGHT = 0;
    public static final double kGroundLevel = 1;
    public static final double kSource = 14.2;     
    public static final double kTrough = 0;  
    public static final double kLevelTwo = 21.8;    //83.5 deg needed for algae removal at same heights as L2 and L3
    public static final double kLevelThree = 36.5;  
    public static final double kElevatorMAXHEIGHT = 38;

  }

   public static class Climber {
    public static final int kClimbingMotorCanID = 52;                        // NEED TO SET
    public static final double kClimberMaxSpeed = 0.7;
    public static final double kDegreesPerRotationConversion = 1.0 / 1.0;    // Need to determine
    public static final double kRotationalVelocityConversion = 1.0;          // Need to determine
    public static final double kMaximumAngle = 90;                           // Should determine to avoid rotating too far
    public static final double kMinimumAngle = 0;                            // Should determine to avoid rotating too far
    public static final double kClimberMaxAutonomousSpeed = 0;               // Probably not necessary unless we use autonomous
    public static final double kClimberKP = 0;                               // Necessary if we attach a button with presets
    public static final double kClimberKI = 0;                               // Necessary if we attach a button with presets
    public static final double kClimberKD = 0;                               // Necessary if we attach a button with presets
  }

}
