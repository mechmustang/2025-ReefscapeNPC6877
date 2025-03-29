// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;

public class Intake extends SubsystemBase {
  private SparkMax m_intakeMotor;
  private RelativeEncoder m_intakeEncoder;
  private SparkFlex m_pivotMotor;
  private RelativeEncoder m_pivotEncoder;


  public Intake(int pIntakePivotMotorCanID, int pIntakeMotorCanID) {
    m_intakeMotor = new SparkMax(pIntakeMotorCanID, MotorType.kBrushless);
    m_intakeEncoder = m_intakeMotor.getEncoder();
    m_pivotMotor = new SparkFlex(pIntakePivotMotorCanID, MotorType.kBrushless);
    m_pivotEncoder = m_pivotMotor.getEncoder();

    SparkFlexConfig intakeMotorConfig = new SparkFlexConfig();
    intakeMotorConfig
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    m_intakeMotor.configure(intakeMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


    SparkFlexConfig pivotMotorConfig = new SparkFlexConfig();
    pivotMotorConfig
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    pivotMotorConfig.encoder
      .positionConversionFactor(Constants.Intake.kDegreesPerRotationConversion)
      .velocityConversionFactor(Constants.Intake.kDegreesVelocityCoversion);
    pivotMotorConfig.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .maxOutput(Constants.Intake.kIntakeMaxAutomousSpeed)
      .minOutput(Constants.Intake.kIntakeMinAutomousSpeed)
      .pidf(
        Constants.Intake.kIntakeKp, 
        Constants.Intake.kIntakeKi, 
        Constants.Intake.kIntakeKd,
        Constants.Intake.kFeedFoward);
   m_pivotMotor.configure(pivotMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

  }

  // GETTERS:
  public double getPosition(){
    return m_pivotEncoder.getPosition();
  }
  
  public boolean atTargetAngle(double pDesiredAngleInDegrees) {
    double ANGLE_TOLERANCE = 2.0;
    return (Math.abs(getPosition() - pDesiredAngleInDegrees) < ANGLE_TOLERANCE);
  }

  // SETTERS:
  public void runIntake(double speed) {
    m_intakeMotor.set(speed);
  } 

  public void stop(){
    m_pivotMotor.set(0);
    m_intakeMotor.set(0);
  }

  public void movePivotBySpeed(double motorPercentage) {
    m_pivotMotor.set(motorPercentage*Constants.Intake.kPivotMaxSpeed);
  }

  public void moveToPosition(double desiredAngleInDegrees) {
    m_pivotMotor.getClosedLoopController().setReference(desiredAngleInDegrees, ControlType.kPosition);
    
  }

  // Command Factory Commands
  public Command intakeForSeconds(double pTimeInSeconds) {
        return new StartEndCommand(
                    () -> runIntake(Constants.Intake.kIntakeSpeed),
                      this::stop,
                      this
                      ).withTimeout(pTimeInSeconds);
  }


  public Command eject() {
        return new StartEndCommand(
                      () -> runIntake(Constants.Intake.kEjectSpeed),    // increase eject speed from kEjectSpeed*0.9 to just kEjectSpeed
                        this::stop,
                        this
                        ).withTimeout(1.75);   // incresed from 0.75 to 1.75
  }

  public Command rotateToAngle(double pAngleInDegrees) {
    return new InstantCommand(() -> moveToPosition(pAngleInDegrees), this)
      .andThen(new WaitUntilCommand(() -> this.atTargetAngle(pAngleInDegrees)));   
  }


  @Override
  public void periodic() {
    //SmartDashboard.putNumber("Intake Pivot Enocoder Value in Degrees", getPosition());
    SmartDashboard.putNumber("Intake Speed", m_intakeEncoder.getVelocity());
    SmartDashboard.putNumber("Actual Arm Angle", getPosition());
  }

}
