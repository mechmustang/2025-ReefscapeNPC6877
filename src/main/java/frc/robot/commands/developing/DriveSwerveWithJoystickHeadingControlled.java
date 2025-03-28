// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.developing;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.SwerveDrive;

/** An example command that uses an example subsystem. */
public class DriveSwerveWithJoystickHeadingControlled extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final SwerveDrive m_SwerveDrive;
  private Joystick m_Joystick;
  private SlewRateLimiter xSpeedRateLimiter, ySpeedRateLimiter, turningSpeedRateLimiter;
  private Rotation2d desiredHeading = new Rotation2d(0);
  private PIDController headingPidController;

  /**
   * Creates a new DriveSwerveWithJoystick command.
   *
   * @param pSwerveSubsystem The swerve drive that will be used by this command.
   * @param pJoystick The joystick that will be used/
   */
  public DriveSwerveWithJoystickHeadingControlled(SwerveDrive pSwerveSubsytem, Joystick pJoystick) {
    m_SwerveDrive = pSwerveSubsytem;
    m_Joystick = pJoystick;
    
    xSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    ySpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxLinearAcceleration);
    turningSpeedRateLimiter = new SlewRateLimiter(Constants.SwerveConstants.kMaxRotationalAcceleration);
    addRequirements(m_SwerveDrive);
    
    desiredHeading = new Rotation2d(0); 
     
    /*CONSTANTS */
    double kp = SmartDashboard.getNumber("Angle KP", 5);
    double ki = SmartDashboard.getNumber("Angle KI", 0);
    double kd = SmartDashboard.getNumber("Angle KD", 1);
    double tolerance = SmartDashboard.getNumber("Angle Tolerance", 2);
    headingPidController = new PIDController(kp, ki, kd);
    headingPidController.enableContinuousInput(-180, 180);
    headingPidController.setTolerance(tolerance);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  public void setDesiredHeading() {
     if (m_Joystick.getRawButtonPressed(1)) {
      desiredHeading = new Rotation2d().fromDegrees(0);
    } else if (m_Joystick.getRawButtonPressed(2)) {
      desiredHeading = new Rotation2d().fromDegrees(90);
    } else if (m_Joystick.getRawButtonPressed(3)) {
      desiredHeading = new Rotation2d().fromDegrees(180);
    } else if (m_Joystick.getRawButton(Constants.OperatorConstants.DrivingJoystick.kReefHeadingButton)){
      // If reef heading button is pressed then the robot will always turn to face the reef
        Pose2d currentPose = m_SwerveDrive.getPose();
        Translation2d currentLocation = currentPose.getTranslation();
        double reefX = 0;
        double reefY = 0;
        Translation2d reefLocation = new Translation2d(reefX, reefY);
        desiredHeading = new Rotation2d(reefLocation.getX()-currentLocation.getX(), reefLocation.getY()-currentLocation.getY());
     } 
    
     // Check turning joystick and adjust desired heading by adding/subtracting 1 degree per cycle. 
    double deltaHeading = -5 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kCCWRotationAxis); 
    desiredHeading.plus(new Rotation2d().fromDegrees(deltaHeading));
     SmartDashboard.putNumber("Desired Heading", desiredHeading.getDegrees());
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    
    double xSpeed = -1 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kForwardBackwardAxis);
    double ySpeed = -1 * m_Joystick.getRawAxis(Constants.OperatorConstants.DrivingJoystick.kLeftRightAxis);
    
    // Apply a deadband for the joystick 
    xSpeed = Math.abs(xSpeed) > Constants.OperatorConstants.kDrivingDeadband ? xSpeed : 0.0;  
    ySpeed = Math.abs(ySpeed) > Constants.OperatorConstants.kDrivingDeadband ? ySpeed : 0.0;
    
    // Set speed 
    xSpeed = xSpeed * Constants.SwerveConstants.kMaxSpeedLimitMetersPerSecond;
    ySpeed = ySpeed * Constants.SwerveConstants.kMaxSpeedLimitMetersPerSecond;
    
    setDesiredHeading();
    double currentHeading = m_SwerveDrive.getRobotHeading().getDegrees();
    double turningSpeed = headingPidController.calculate(currentHeading,desiredHeading.getDegrees());
    if (headingPidController.atSetpoint()) {
      turningSpeed = 0;
    } 
    turningSpeed = turningSpeed * Constants.SwerveConstants.kMaxRotationalSpeedLimitRadiansPerSecond;
    // Recalculate x or y speed to protect robot from too quick of acceleration/decelration
    xSpeed = xSpeedRateLimiter.calculate(xSpeed);
    ySpeed = ySpeedRateLimiter.calculate(ySpeed);
    turningSpeed = turningSpeedRateLimiter.calculate(turningSpeed);
        
    boolean fieldOriented = !m_Joystick.getRawButton(Constants.OperatorConstants.DrivingJoystick.kRobotOrientedFinesseButton); 
    SmartDashboard.putBoolean("Operating Field Oreinted", fieldOriented);
    m_SwerveDrive.drive(xSpeed, ySpeed,turningSpeed, fieldOriented);
   
  // Check for other button presses
    if (m_Joystick.getRawButtonPressed(Constants.OperatorConstants.DrivingJoystick.kResetGyroButton)) {
      m_SwerveDrive.resetGyroscope();
    }

    if (m_Joystick.getRawButtonPressed(Constants.OperatorConstants.DrivingJoystick.kResetPoseButton)) {
      m_SwerveDrive.resetPose(new Pose2d(0, 0, new Rotation2d(0)));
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
