package frc.robot.subsystems;
/* 
import com.revrobotics.RelativeEncoder;
import com.revrobotics.SparkMax;
import com.revrobotics.SparkBase.ControlType;
import com.revrobotics.SparkBase.PersistMode;
import com.revrobotics.SparkBase.ResetMode;
import com.revrobotics.SparkLowLevel.MotorType;
import com.revrobotics.config.SparkMaxConfig;
import com.revrobotics.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
*/

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;

public class ElevatorSM extends SubsystemBase {
  private SparkMax liftMotor;
  private RelativeEncoder liftEncoder;

  public ElevatorSM(int liftMotorCanID) {
    liftMotor = new SparkMax(liftMotorCanID, MotorType.kBrushless);
    liftEncoder = liftMotor.getEncoder();
    
    SparkMaxConfig liftMotorConfig = new SparkMaxConfig();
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
      .pid(
        Constants.Elevator.kElevatorKP, 
        Constants.Elevator.kElevatorKI, 
        Constants.Elevator.kElevatorKD
      );
    
    liftMotor.configure(liftMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public double getPosition() {
    return liftEncoder.getPosition();
  }

  public boolean atTargetHeight(double pHeightInInches) {
    double HEIGHT_TOLERANCE = 1.0;
    return (Math.abs(getPosition() - pHeightInInches) < HEIGHT_TOLERANCE);
  }

  public void moveToPosition(double desiredPositionInInches) {
    liftMotor.getClosedLoopController().setReference(desiredPositionInInches, ControlType.kPosition);
    SmartDashboard.putNumber("Desired Elevator Height (inches)", desiredPositionInInches);
  }

  public void moveBySpeed(double motorPercentage) {
    if (getPosition() > Constants.Elevator.kElevatorMAXHEIGHT && motorPercentage > 0) {
      stop();
      System.err.println("CANT raise elevator because we're above max height set in constants.");
    } else if (getPosition() < Constants.Elevator.kElevatorMINHEIGHT && motorPercentage < 0) {
      stop();
      System.err.println("CANT lower elevator because we're below min height set in constants.");
    } else {
      liftMotor.set(motorPercentage);
    }
  }

  public void stop() {
    liftMotor.set(0);
  }

  public Command moveToHeight(double pHeightInInches) {
    return new InstantCommand(() -> moveToPosition(pHeightInInches), this)
      .andThen(new WaitUntilCommand(() -> this.atTargetHeight(pHeightInInches)));   
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Actual Elevator Height (inches): ", getPosition());
  }
}
