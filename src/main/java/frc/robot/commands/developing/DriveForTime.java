// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.developing;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.SwerveDrive;

/** An example command that uses an example subsystem. */
public class DriveForTime extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final SwerveDrive m_SwerveDrive;
  private double m_speed;
  private double m_startTime, m_time;
  private Rotation2d m_desiredHeading;

  /**
   * Creates a new DriveSwerveWithJoystick command.
   *
   * @param pSwerveSubsystem The swerve drive that will be used by this command.
   * @param pJoystick The joystick that will be used/
   */
  public DriveForTime(SwerveDrive pSwerveSubsytem, Rotation2d pDesiredHeading, double pSpeedMetersPerSecond, double pTimeInMilliseconds){
    m_SwerveDrive = pSwerveSubsytem;
    addRequirements(m_SwerveDrive);

    m_time = pTimeInMilliseconds;
    m_desiredHeading = pDesiredHeading;
    m_speed = pSpeedMetersPerSecond;
    
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    System.out.println("Starting Drive For Time");
    m_startTime = System.currentTimeMillis();
    //m_chassis.arcadeDrive(0, 0);
    //m_gryoSetPoint = m_chassis.getGyroValue();
    
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double xSpeed = m_desiredHeading.getCos()*m_speed;
    double ySpeed = m_desiredHeading.getSin()*m_speed;
    double turningSpeed = 0;
    
    m_SwerveDrive.drive(xSpeed,ySpeed,turningSpeed,false);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_SwerveDrive.stop();
    System.out.println("Ending Drive Forward");
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    
    double elapsedTime = System.currentTimeMillis() - m_startTime;
    return (elapsedTime > m_time);

  }
}
