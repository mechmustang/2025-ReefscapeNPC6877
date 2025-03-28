// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;


import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;

public class Elevator extends SubsystemBase {
  private SparkFlex liftMotor;
  private RelativeEncoder liftEncoder;
  private DigitalInput limitSwitch;
  private boolean safeMode = true;

  
  public Elevator(int liftMotorCanID) {
    liftMotor = new SparkFlex(liftMotorCanID, MotorType.kBrushless);
    liftEncoder = liftMotor.getEncoder();
    SparkFlexConfig liftMotorConfig = new SparkFlexConfig();
    liftMotorConfig
      .inverted(true)
      .idleMode(IdleMode.kBrake);
    liftMotorConfig.encoder
      .positionConversionFactor(Constants.Elevator.kInchesPerRotationConversion)
      .velocityConversionFactor(Constants.Elevator.kInchesVelocityCoversion);
    liftMotorConfig.closedLoop
      .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
      .maxOutput(Constants.Elevator.kElevatorMaxAutomousSpeed)
      .minOutput(Constants.Elevator.kElevatorMinAutomousSpeed)
      .pidf(
        Constants.Elevator.kElevatorKP, 
        Constants.Elevator.kElevatorKI, 
        Constants.Elevator.kElevatorKD,
        Constants.Elevator.kElevatorFF);
   liftMotor.configure(liftMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

   limitSwitch = new DigitalInput(0);

   new Trigger(() -> !limitSwitch.get())
   .onTrue(new InstantCommand(() -> liftEncoder.setPosition(0), this));

  }

  // TO DO:  
  // function that movestoposition(height )
  // function that movestopreset()
  // fucntion that movesbyspped
  
  // GETTERS:
  public double getPosition() {
    
    return liftEncoder.getPosition();
  }

  public boolean atTargetHeight(double pHeightInInches) {
    double HEIGHT_TOLERANCE = 1.0;
    return (Math.abs(getPosition() - pHeightInInches) < HEIGHT_TOLERANCE);
  }

  // SETTERS:
  public void toggleSafeMode() {
    safeMode = !safeMode;
  }

  public void moveToPosition(double desiredPositionInInches) {
    //liftEncoder.setPosition(-1*desiredPositionInInches);
    liftMotor.getClosedLoopController().setReference(desiredPositionInInches, ControlType.kPosition);

    SmartDashboard.putNumber("Desired Elevator Height (inches)", desiredPositionInInches);
  }

  public void moveBySpeed(double motorPercentage) {
    if (safeMode) {
      if (getPosition() > Constants.Elevator.kElevatorMAXHEIGHT && motorPercentage > 0) {
      stop();
      System.err.println("CANT raise elevator because we're above max height set in constants.");
      } else if (getPosition() < Constants.Elevator.kElevatorMINHEIGHT && motorPercentage < 0) {
      stop();
      System.err.println("CANT lower elevator because we're below min height set in constants.");
      } else {
      liftMotor.set(motorPercentage);
      }
    } else {
      liftMotor.set(motorPercentage);
    }
  }

  public void stop() {
    liftMotor.set(0);
  }

  public Command moveToHeight(double pHeightInInches) {
    return new InstantCommand(() -> moveToHeight(pHeightInInches), this)
      .andThen(new WaitUntilCommand(() -> this.atTargetHeight(pHeightInInches)));   
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Actual Elevator Height (inches): ", getPosition());
    SmartDashboard.putBoolean("Limit Switch Value", limitSwitch.get());
    SmartDashboard.putBoolean("Elevator SafeMode", safeMode);
  }
  
}
