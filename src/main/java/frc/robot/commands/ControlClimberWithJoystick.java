// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.Constants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Elevator;

import java.lang.management.OperatingSystemMXBean;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;

public class ControlClimberWithJoystick extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final Climber m_climber;
  private final Joystick m_joystick, m_joystick2;

  public ControlClimberWithJoystick(Climber p_climber, Joystick p_Joystick, Joystick p_Joystick2) {
    m_climber = p_climber;
    m_joystick = p_Joystick;
    m_joystick2 = p_Joystick2;
 
    addRequirements(m_climber);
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

    // Single Joystick commands....
    double climbingSpeed = m_joystick.getRawAxis(OperatorConstants.DrivingJoystick.kClimbingUpAxis) - m_joystick.getRawAxis(OperatorConstants.DrivingJoystick.kClimbingDownAxis);

    // Double Joystick commands...  
    if (m_joystick2.getRawButton(OperatorConstants.ControlJoystick.kClimbingUpButton))
    {
      climbingSpeed = 0.7;
    } else if (m_joystick2.getRawButton(OperatorConstants.ControlJoystick.kClimbingDownButton)){
      climbingSpeed = -0.7;
    }

    m_climber.move(climbingSpeed);    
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
