// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.SwerveDrive;

/** An example command that uses an example subsystem. */
public class DriveSwerveWithJoystick extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final SwerveDrive m_SwerveDrive;
  private Joystick m_Joystick;
  private SlewRateLimiter xSpeedRateLimiter, ySpeedRateLimiter, turningSpeedRateLimiter;
  
  /**
   * Creates a new DriveSwerveWithJoystick command.
   *
   * @param pSwerveSubsystem The swerve drive that will be used by this command.
   * @param pJoystick The joystick that will be used/
   */
  public DriveSwerveWithJoystick(SwerveDrive pSwerveSubsytem, Joystick pJoystick) {
    m_SwerveDrive = pSwerveSubsytem;
    m_Joystick = pJoystick;

    //SmartDashboard.putBoolean("Cubic Joystick", false);
    //double sl = SmartDashboard.getNumber("SlewLimiter", Constants.SwerveConstants.max);
    //double tsl = SmartDashboard.getNumber("Turning SlewLimiter", 7);
    xSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    ySpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    turningSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxRotationalAcceleration);
    
    //xSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    //ySpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    //turningSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxRotationalAcceleration);
    addRequirements(m_SwerveDrive);

  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double xSpeed = -1 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kForwardBackwardAxis);
    double ySpeed = -1 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kLeftRightAxis);
    double turningSpeed = -1 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kCCWRotationAxis); 
    
    
    /*
    if (SmartDashboard.getBoolean("Cubic Joystick", true)) {
      xSpeed = Math.pow(xSpeed, 3.0);
      ySpeed = Math.pow(ySpeed, 3.0);
      turningSpeed = Math.pow(turningSpeed, 3.0);
    }*/

    if (m_Joystick.getRawButton(Constants.OperatorConstants.DrivingJoystick.kRobotOrientedFinesseButton) ||
        m_Joystick.getRawButton(Constants.OperatorConstants.DrivingJoystick.kFieldOrientedFinesseButton)) {
      // Set speed 
      xSpeed = xSpeed * Constants.SwerveConstants.kFinesseMaxSpeedLimitMetersPerSecond;
      ySpeed = ySpeed * Constants.SwerveConstants.kFinesseMaxSpeedLimitMetersPerSecond;
      turningSpeed = turningSpeed * Constants.SwerveConstants.kFinnesseMaxRotationalSpeedLimitRadiansPerSecond;

    } else {
      // NORMAL DRIVING MODE:
      // Apply a deadband for the joystick 
      xSpeed = Math.abs(xSpeed) > Constants.OperatorConstants.kDrivingDeadband ? xSpeed : 0.0;  
      ySpeed = Math.abs(ySpeed) > Constants.OperatorConstants.kDrivingDeadband ? ySpeed : 0.0;
      turningSpeed = Math.abs(turningSpeed) > Constants.OperatorConstants.kRotatingDeadband ? turningSpeed : 0.0;

      // Set speed 
      xSpeed = xSpeed * Constants.SwerveConstants.kMaxSpeedLimitMetersPerSecond;
      ySpeed = ySpeed * Constants.SwerveConstants.kMaxSpeedLimitMetersPerSecond;
      turningSpeed = turningSpeed * Constants.SwerveConstants.kMaxRotationalSpeedLimitRadiansPerSecond;

      // Recalculate x or y speed to protect robot from too quick of acceleration/decelration
      xSpeed = xSpeedRateLimiter.calculate(xSpeed);
      ySpeed = ySpeedRateLimiter.calculate(ySpeed);
      turningSpeed = turningSpeedRateLimiter.calculate(turningSpeed);
    }


    boolean fieldOriented = !(m_Joystick.getRawButton(Constants.OperatorConstants.DrivingJoystick.kRobotOrientedFinesseButton));
    SmartDashboard.putBoolean("Operating Field Oriented", fieldOriented);
    m_SwerveDrive.drive(xSpeed, ySpeed, turningSpeed, fieldOriented);
  

  // Check for other button presses
    if (m_Joystick.getRawButtonPressed(Constants.OperatorConstants.DrivingJoystick.kResetGyroButton)) {
      m_SwerveDrive.resetGyroscope();
    }

    if (m_Joystick.getRawButtonPressed(Constants.OperatorConstants.DrivingJoystick.kResetPoseButton)) {
      m_SwerveDrive.resetPose(new Pose2d(0, 0, new Rotation2d(0)));
    }

    if (m_Joystick.getRawButtonPressed(Constants.OperatorConstants.DrivingJoystick.kXStanceButton)) {
      m_SwerveDrive.xStance();
    }
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_SwerveDrive.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    
    return false;
  }
}
