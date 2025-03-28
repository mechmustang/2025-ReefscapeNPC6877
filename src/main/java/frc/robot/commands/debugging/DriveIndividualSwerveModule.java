// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.debugging;
import frc.robot.subsystems.SwerveDrive;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

/** An example command that uses an example subsystem. */
public class DriveIndividualSwerveModule extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private SwerveDrive m_SwerveDrive;
  private Joystick m_Joystick;
  private String currentModuleString = "FrontLeft";
  
  /**
   * Creates a new InvidiualSwerveModuleCommand.
   *
   * @param pSwerveDrive The swerve drive passed into this command.
   * @param pDrivingJoystick 
   */
  public DriveIndividualSwerveModule(SwerveDrive pSwerveDrive, Joystick pDrivingJoystick) {
    m_SwerveDrive = pSwerveDrive;
    m_Joystick = pDrivingJoystick;

    addRequirements(m_SwerveDrive);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if (m_Joystick.getRawButton(1)) {currentModuleString = "FrontLeft";}
    if (m_Joystick.getRawButton(2)) {currentModuleString = "BackLeft";}
    if (m_Joystick.getRawButton(3)) {currentModuleString = "BackRight";}
    if (m_Joystick.getRawButton(4)) {currentModuleString = "FrontRight";}

    double x = -1*m_Joystick.getRawAxis(3);
    double y = -1*m_Joystick.getRawAxis(2);
    
    Rotation2d desiredHeading = new Rotation2d(0);
    if (x * x + y * y > 0.5) {
      desiredHeading = new Rotation2d(x, y);
    } 

    //SmartDashboard.putNumber(currentModuleString + " desiredAngle: ",desiredHeading.getDegrees());
    
    m_SwerveDrive.driveSpecificModule(currentModuleString, 2, desiredHeading);
  }


  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

 
  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
