// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.UsbCamera;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  private Command m_autonomousCommand;

  private final RobotContainer m_robotContainer;

  public Robot() {
    DataLogManager.start(); // starts logging Network tables to disk
    DriverStation.startDataLog(DataLogManager.getLog()); // starts logging driver station data (joysticks, modes, etc.)
    


    SmartDashboard.putString("Code Version:",Constants.RobotConstants.kCodeVersion);
    m_robotContainer = new RobotContainer();  
   }

  @Override
  public void robotPeriodic() {
    CommandScheduler.getInstance().run();
  }

  @Override
  public void disabledInit() {
    System.err.println("Disabled Initialized");
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void disabledExit() {}


  @Override
  public void autonomousInit() {
    m_robotContainer.m_swerveDrive.resetPose(new Pose2d(0,0, new Rotation2d(0)));
    System.err.println("Autonomous Initialized");
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();
    System.err.println("Scheduling command: " + m_autonomousCommand.getClass().getName());
    if (m_autonomousCommand != null) {
      System.err.println("Scheudling autonomous mode.");
      m_autonomousCommand.schedule();
    } else {
      System.err.println("No autonomous mode was scheduled.");
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {
    System.err.println("Exiting Autonomous Mode");
  }

  
  @Override
  public void teleopInit() {
    System.err.println("TeleOp Initialized");

    CommandScheduler.getInstance().cancelAll();    
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    System.err.println("Cancelled any previous commands.");
    
    m_robotContainer.setTelopDefaultCommands();
    System.err.println("Set Default Commands for Teleop");

  }

  @Override
  public void teleopPeriodic() {
  }

  @Override
  public void teleopExit() {}

  @Override
  public void testInit() {
    System.err.println("Testing Mode Initialized");
    CommandScheduler.getInstance().cancelAll();
    System.err.println("Cancelled any previous commands.");
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void testExit() {}
}
