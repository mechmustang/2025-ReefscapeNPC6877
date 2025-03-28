// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.Constants;
import frc.robot.subsystems.Elevator;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj2.command.Command;

public class ControlElevatorWithJoystick extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final Elevator m_elevator;
  private final Joystick m_joystick;
  private double m_desiredHeight;
  private boolean m_safeMode = true;

  public ControlElevatorWithJoystick(Elevator p_elevator, Joystick p_Joystick) {
    m_elevator = p_elevator;
    m_joystick = p_Joystick;
    m_desiredHeight = 0;  
 
    addRequirements(m_elevator);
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
      m_desiredHeight = Constants.Elevator.kGroundLevel;
      System.err.println("Pressed Ground Button");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToTroughButton)) {
      m_desiredHeight = Constants.Elevator.kTrough;
      System.err.println("Pressed Trough");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToLevelThreeButton)) {
      m_desiredHeight = Constants.Elevator.kLevelThree;
      System.err.println("Pressed level Three button");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToLevelTwoButton)) {
      m_desiredHeight = Constants.Elevator.kLevelTwo;
      System.err.println("Pressed level two button");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.goToSourceButton)) {
      m_desiredHeight = Constants.Elevator.kSource;
      System.err.println("Pressed Source button");
    }
    if (m_joystick.getRawButton(Constants.OperatorConstants.ControlJoystick.toggleSafeElevatorMode)) {
       System.err.println("Pressed Elevator Toggle Safe button");  
       m_elevator.toggleSafeMode();
    }

    // Drives the elevator unprotected by the joystick...
    double joysticklevel = -1 * m_joystick.getRawAxis(Constants.OperatorConstants.ControlJoystick.elevatorUpDownAxis);

    if (Math.abs(joysticklevel) > Constants.OperatorConstants.kElevatorDeadband) {
      m_elevator.moveBySpeed(joysticklevel * Constants.Elevator.kElevatorMaxSpeed);
      m_desiredHeight = m_elevator.getPosition();

    } else {
      m_elevator.moveToPosition(m_desiredHeight);
      m_joystick.setRumble(RumbleType.kLeftRumble, 1.0);
    }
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
