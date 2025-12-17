// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import org.ejml.dense.block.MatrixOps_MT_DDRB;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class SwerveModule extends SubsystemBase {

  int driveMotorCanID, turningMotorCanID, absoluteEnocderCanID;
  SparkMax driveMotor;
  SparkMax turningMotor;
  CANcoder absoluteAngleEncoder;
  Translation2d moduleLocation;
  String idString;
  SparkClosedLoopController turningPIDController;
  Rotation2d absoluteEncoderOffsetRadians, absoluteEncoderReadingAtStartup; 
  public SwerveModuleState m_desiredSwerveModuleState = new SwerveModuleState();

  /** Creates a new SwerveModule. */
  public SwerveModule(
        int pDriveMotorCanID,
        int pTurningMotorCanID,
        int pAbsoluteEncoderCanID,
        Translation2d location,
        String name,
        Rotation2d pAngleEncoderOffsetRadians,
        boolean pDrivingMotorReversed) 
  {
    idString = name;
    moduleLocation = location;
    driveMotorCanID = pDriveMotorCanID;
    turningMotorCanID = pTurningMotorCanID;
    absoluteEnocderCanID = pAbsoluteEncoderCanID;

    // Set drive motor and configurations
    // See https://docs.revrobotics.com/brushless/revlib/revlib-overview/migrating-to-revlib-2025
    driveMotor = new SparkMax(driveMotorCanID, MotorType.kBrushless);
    SparkMaxConfig driveMotorConfig = new SparkMaxConfig();
    driveMotorConfig
        .inverted(pDrivingMotorReversed)
        .idleMode(IdleMode.kCoast);
    driveMotorConfig.encoder
        .positionConversionFactor(Constants.SwerveConstants.kDrivingMotorsPositionConversionFactor)
        .velocityConversionFactor(Constants.SwerveConstants.kDrivingMotorsVelocityConversionFactor);
    driveMotorConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(
          Constants.SwerveConstants.kDrivingMotorKP,
          Constants.SwerveConstants.kDrivingMotorkI,
          Constants.SwerveConstants.kDrivingMotorkD);   
    driveMotor.configure(driveMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Set turning motor and configuration
    // See https://docs.revrobotics.com/brushless/revlib/revlib-overview/migrating-to-revlib-2025
    turningMotor = new SparkMax(turningMotorCanID, MotorType.kBrushless);
    SparkMaxConfig turningMotorConfig = new SparkMaxConfig();
    turningMotorConfig
      .inverted(true)
      .idleMode(IdleMode.kCoast);
    turningMotorConfig.encoder
      .positionConversionFactor(Constants.SwerveConstants.kTurningMotorPositionConversionFactor)
      .velocityConversionFactor(Constants.SwerveConstants.kTurningMotorVelocityConversionFactor);
    turningMotorConfig.closedLoop
    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
    .pid(
      Constants.SwerveConstants.kTurningMotorKP,
      Constants.SwerveConstants.kTurningMotorKI,
      Constants.SwerveConstants.kTurningMotorKD)
    .positionWrappingEnabled(true).positionWrappingInputRange(0, 2*Math.PI);
    turningMotor.configure(turningMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  
    // Set absolute angle Encoder and values:
    absoluteAngleEncoder = new CANcoder(absoluteEnocderCanID);

    // Reset turning motor encoders to match absolute angle encoders
    resetEncoders();

    absoluteEncoderOffsetRadians = pAngleEncoderOffsetRadians;
    absoluteEncoderReadingAtStartup = new Rotation2d(Units.rotationsToRadians(absoluteAngleEncoder.getAbsolutePosition().getValueAsDouble()));

  };


  // Getters
  
  /** 
  * @return Current angle of the wheel from as Rotation2d value
  */
  public Rotation2d getAngle() {
    return new Rotation2d(turningMotor.getEncoder().getPosition());
  }

  public Rotation2d getRobotRelativeWheelHeading() {
    return new Rotation2d(turningMotor.getEncoder().getPosition() + absoluteEncoderReadingAtStartup.getRadians() - absoluteEncoderOffsetRadians.getRadians());
  }

/**
  * Get the velocity of the wheel. 
  *
  * @return Number the velocity of the wheel in m/s
*/
public double getVelocity() {
    return driveMotor.getEncoder().getVelocity();
  }


public SwerveModulePosition getPosition() {
    SmartDashboard.putNumber(idString + "angle for getPosition", getAngle().getDegrees());
    SmartDashboard.putNumber(idString + "RRWH for getPosition", getRobotRelativeWheelHeading().getDegrees());
    return new SwerveModulePosition(driveMotor.getEncoder().getPosition(), getRobotRelativeWheelHeading());
  }

public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocity(), getAngle());
  }

public SwerveModuleState getRobotRelativeState() {
  return new SwerveModuleState(getVelocity(), getRobotRelativeWheelHeading());
  
}

public SwerveModuleState getDesiredState() {
  return m_desiredSwerveModuleState;

}

  // Setters:
  public void resetEncoders(){
    driveMotor.getEncoder().setPosition(0);
    turningMotor.getEncoder().setPosition(0);
  }

  public Rotation2d requiredAngle(Rotation2d desiredAngle) {
    return desiredAngle.plus(absoluteEncoderOffsetRadians).minus(absoluteEncoderReadingAtStartup);
  }

  public void setState(SwerveModuleState desiredSwerveModuleState) {  
    
    if (Math.abs(desiredSwerveModuleState.speedMetersPerSecond) < 0.01) {
      stop();
      return;
    }
    m_desiredSwerveModuleState = desiredSwerveModuleState;
    
    Rotation2d desiredAngle = desiredSwerveModuleState.angle;
    Rotation2d requiredAnglePreOptimized = requiredAngle(desiredAngle);
    SwerveModuleState requiredSwerveModuleState = new SwerveModuleState(desiredSwerveModuleState.speedMetersPerSecond, requiredAnglePreOptimized);
    
    requiredSwerveModuleState.optimize(getState().angle);
    double requiredVelocity = requiredSwerveModuleState.speedMetersPerSecond;
    Rotation2d requiredAngle = requiredSwerveModuleState.angle;
    driveMotor.getClosedLoopController().setReference(requiredVelocity, ControlType.kVelocity);
    turningMotor.getClosedLoopController().setReference(requiredAngle.getRadians(), ControlType.kPosition);
  
    //SmartDashboard.putString(idString + " state set to ", requiredSwerveModuleState.toString());
  }
  
  
  public void stop() {
    driveMotor.getClosedLoopController().setReference(0, ControlType.kVelocity);
  }
  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    // SmartDashboard.putNumber(idString + " absolute angle encoder in degrees:", Units.rotationsToDegrees(absoluteAngleEncoder.getAbsolutePosition().getValueAsDouble()));
    // SmartDashboard.putNumber(idString + " robot relative angle:", getRobotRelativeWheelHeading().getDegrees());
    // SmartDashboard.putNumber(idString + " driving velocity:", getVelocity());
  }


  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
