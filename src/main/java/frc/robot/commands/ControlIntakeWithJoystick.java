// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.Constants;
import frc.robot.Constants.OperatorConstants.ControlJoystick;
import frc.robot.subsystems.Intake;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;


public class ControlIntakeWithJoystick extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final Intake m_intake;
  private final Joystick m_joystick;
  private double m_desiredPivotPosition = 0;

  public ControlIntakeWithJoystick(Intake p_intakeSubsystem, Joystick p_Joystick) {
    m_intake = p_intakeSubsystem;
    m_joystick = p_Joystick;
    m_desiredPivotPosition = m_intake.getPosition();
    
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(m_intake);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    // This chunk happens once at the beginning ...

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    /* todo:
      get whether a joystick is up or down... and call elevator.movebyspeed()
      get wheter a button is pressed and call elevator.movetopreset(....)
    */
    
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToGroundButton)) {
      m_desiredPivotPosition = Constants.Intake.kGroundLevelAngle;
      System.err.println("Pressed Ground Button");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToTroughButton)) {
      m_desiredPivotPosition = Constants.Intake.kTroughAngle;
      System.err.println("Pressed Trough");

    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToLevelTwoButton)) {
      m_desiredPivotPosition = Constants.Intake.kLevelTwoAngle;
      System.err.println("Pressed Level Two");

    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToLevelThreeButton)) {
      m_desiredPivotPosition = Constants.Intake.kLevelThreeAngle;
      System.err.println("Pressed Level Three");

    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToSourceButton)) {
      m_desiredPivotPosition = Constants.Intake.kSourceAngle;
      System.err.println("Pressed Source");

    }

    double joysticklevel = m_joystick.getRawAxis(Constants.OperatorConstants.ControlJoystick.kPivotUpDownAxis);    
    if (Math.abs(joysticklevel) > Constants.OperatorConstants.kPivotDeadband) {
      if (Constants.Intake.kInvertedMovement) {
        m_intake.movePivotBySpeed(-1 * joysticklevel * Constants.Intake.kPivotMaxSpeed);
      } else {
        m_intake.movePivotBySpeed(joysticklevel * Constants.Intake.kPivotMaxSpeed);
      }
      m_desiredPivotPosition = m_intake.getPosition();
      

      //m_intake.movePivotBySpeed(joysticklevel * Constants.Intake.kPivotMaxSpeed);
      //m_desiredPivotPosition = m_intake.getPosition();
    } else {
      // Hold At Current Position
      m_intake.moveToPosition(m_desiredPivotPosition);
    }
    
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.kIntakeButton)) { 
      //m_intake.runIntake(Constants.Intake.kIntakeSpeed);
    } else if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.kEjectButton)) {
      //m_intake.runIntake(Constants.Intake.kEjectSpeed);
    } else {
      double intakeSpeed = Constants.Intake.kIntakeSpeed * m_joystick.getRawAxis(Constants.OperatorConstants.ControlJoystick.kIntakeAxis);
      double ejectSpeed = Constants.Intake.kEjectSpeed * m_joystick.getRawAxis(Constants.OperatorConstants.ControlJoystick.kEjectAxis);
      double combinedSpeed = intakeSpeed + ejectSpeed;
      m_intake.runIntake(combinedSpeed);  
    }

    SmartDashboard.putNumber("Desired Pivot Point:", m_desiredPivotPosition);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {

  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    
    return false;
  }
}
