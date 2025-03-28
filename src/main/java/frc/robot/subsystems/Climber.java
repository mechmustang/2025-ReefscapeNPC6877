// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Climber extends SubsystemBase {
  private SparkFlex m_climberMotor;
  private RelativeEncoder m_climberEncoder;
    
  public Climber() {
    m_climberMotor = new SparkFlex(Constants.Climber.kClimbingMotorCanID, MotorType.kBrushless);
    m_climberEncoder = m_climberMotor.getEncoder();
    
    SparkFlexConfig climberMotorConfig = new SparkFlexConfig();
    climberMotorConfig
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    climberMotorConfig.encoder
      .positionConversionFactor(Constants.Climber.kDegreesPerRotationConversion)
      .velocityConversionFactor(Constants.Climber.kRotationalVelocityConversion);
    climberMotorConfig.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .maxOutput(Constants.Climber.kClimberMaxAutonomousSpeed)
      .minOutput(Constants.Climber.kClimberMaxAutonomousSpeed)
      .pidf(
        Constants.Climber.kClimberKP, 
        Constants.Climber.kClimberKI, 
        Constants.Climber.kClimberKD,
        Constants.Climber.kClimberKP);

   m_climberMotor.configure(climberMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  /**
   * @param double climbingSpeed Desired motor speed from 1 to -1 
   *   and the climber will scale up/down to maximum speed allowed in constants. 
   */
  public void move(double climbingSpeed) {
    m_climberMotor.set(climbingSpeed*Constants.Climber.kClimberMaxSpeed);
  }
  
  @Override
  public void periodic() {
    SmartDashboard.putNumber("Climber encoder Value", m_climberEncoder.getPosition());
  }

}
