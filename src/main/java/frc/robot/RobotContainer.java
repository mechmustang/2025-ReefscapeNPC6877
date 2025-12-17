// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.DriveSwerveWithJoystick;
import frc.robot.commands.developing.DriveForTime;
import frc.robot.commands.CommandFactory;
import frc.robot.commands.ControlClimberWithJoystick;
import frc.robot.commands.ControlElevatorWithJoystick;
import frc.robot.commands.ControlIntakeWithJoystick;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.SwerveDrive;
import frc.robot.subsystems.Vision;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  public final SwerveDrive m_swerveDrive;
  public final Elevator m_elevator;
  public final Intake m_intake;
  public final Climber m_climber;
  public final CommandFactory m_commandFactory;
  public final Vision m_vision;

  public SendableChooser<String> m_DriveCommandChooser = new SendableChooser<String>();
  public SendableChooser<String> m_AutonomousCommandChooser = new SendableChooser<String>();
  
  // The joysticks that will controll the robot are defined here...
  private final Joystick m_driverJoystick = new Joystick(OperatorConstants.kDriverJoystickPort);
  private final Joystick m_controlJoystick = new Joystick(OperatorConstants.kControlJoystickPort);

  // Replace with CommandPS4Controller or CommandJoystick if needed
  //private final JoystickButton resetGyroButton = new JoystickButton(m_driverController, 1);
  //private final DriveSwerveWithJoystick m_DriveSwerveWithJoystick = new DriveSwerveWithJoystick(m_swerveDrive, null, null, null, null)

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    //Construct our subsystems
    m_swerveDrive = new SwerveDrive();
    m_elevator = new Elevator(Constants.Elevator.kElevatorMotorCanID);
    m_intake = new Intake(Constants.Intake.kIntakePivotMotorCanID, Constants.Intake.kintakeMotorCanID);
    m_climber = new Climber();
    m_commandFactory = new CommandFactory(m_swerveDrive, m_elevator, m_intake);
    m_vision = new Vision();


    setUpChoosers();
  
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureButtonBindings() {
    // https://docs.wpilib.org/en/stable/docs/software/commandbased/binding-commands-to-triggers.html
    //resetGyroButton.whileTrue(new InstantCommand(()-> {m_swerveDrive.zeroGyroscope();}));

  }

  private void setUpChoosers() {
    m_DriveCommandChooser.setDefaultOption("Swerve With Joystick","Swerve With Joystick");
    m_DriveCommandChooser.addOption("Individual Modules (debugging)", "Individual Modules");
    m_DriveCommandChooser.addOption("Heading Controlled (experimental)", "Heading Controlled");
    SmartDashboard.putData("Choose Drive Mode", m_DriveCommandChooser);
    
    //SmartDashboard.putNumber("SlewLimiter", 3);
    //SmartDashboard.putNumber("Turning SlewLimiter", 3);
    //SmartDashboard.putNumber("Angle KP", 1);
    //SmartDashboard.putNumber("Angle KI", 0);
    //SmartDashboard.putNumber("Angle KD", 0);
    //SmartDashboard.putNumber("Angle Tolerance", 3);

    //m_AutonomousCommandChooser.setDefaultOption("Backup 1 Meters", "Backup 1 Meters");
    //m_AutonomousCommandChooser.addOption("Backup 2 Meters", "Backup 2 Meters");
    //m_AutonomousCommandChooser.addOption("Backup 3 Meters", "Backup 3 Meters");
    //m_AutonomousCommandChooser.addOption("backup and turn", "backup and turn");
    m_AutonomousCommandChooser.setDefaultOption("backward for two seconds", "drive for time");
    m_AutonomousCommandChooser.addOption("backward for 10 seconds", "Backup 10 Seconds");
    //m_AutonomousCommandChooser.addOption("drive to 1,1 eject, return", "drive to 1,1 eject, return");
    //m_AutonomousCommandChooser.addOption("eject!", "eject!");
    //m_AutonomousCommandChooser.addOption("intake for 2 seconds", "intake for 2 seconds");
    //m_AutonomousCommandChooser.addOption("raise elevator to 12 inches", "raise elevator to 12 inches");
    m_AutonomousCommandChooser.addOption("do nothing", "do nothing");
    m_AutonomousCommandChooser.addOption("Forward for time, eject, escape for time", "MoveForwardEjectMoveSideways");
    m_AutonomousCommandChooser.addOption("Rotate for Time:", "rotate for time");
    m_AutonomousCommandChooser.addOption("UNTESTED: Rotate, move, eject", "RotateMoveEject");
    m_AutonomousCommandChooser.addOption("UNTESTED: Backup, Rotate, move, eject", "BackupRotateMoveEject");
    m_AutonomousCommandChooser.addOption("UNTESTED: Rotate Arm to 70", "RotateArmTo70");
    m_AutonomousCommandChooser.addOption("UNTESTED: Rotate to 140", "RotateTo140");

    SmartDashboard.putData("Choose Autonomus Mode", m_AutonomousCommandChooser);
    
    
}

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public void setTelopDefaultCommands() {
    //m_swerveDrive.setDefaultCommand(new DriveIndividualSwerveModule(m_swerveDrive, m_driverJoystick));
    //m_swerveDrive.setDefaultCommand(new DriveSwerveWithJoystickHeadingControlled(m_swerveDrive, m_driverController));
    /* 
    if (m_DriveCommandChooser.getSelected() == "Individual Modules"){
      m_swerveDrive.setDefaultCommand(new DriveIndividualSwerveModule(m_swerveDrive, m_driverJoystick));
    } else if (m_DriveCommandChooser.getSelected() == "Swerve With Joystick") {
      m_swerveDrive.setDefaultCommand(new DriveSwerveWithJoystick(m_swerveDrive, m_driverJoystick));
    } else if (m_DriveCommandChooser.getSelected() == "Heading Controlled") {
      m_swerveDrive.setDefaultCommand(new DriveSwerveWithJoystickHeadingControlled(m_swerveDrive, m_driverJoystick));
    }
    */
    
    m_swerveDrive.setDefaultCommand(new DriveSwerveWithJoystick(m_swerveDrive, m_driverJoystick));
    m_intake.setDefaultCommand(new ControlIntakeWithJoystick(m_intake, m_controlJoystick));
    m_elevator.setDefaultCommand(new ControlElevatorWithJoystick(m_elevator, m_controlJoystick));
    m_climber.setDefaultCommand(new ControlClimberWithJoystick(m_climber, m_driverJoystick, m_controlJoystick));
  }

  
  public Command getAutonomousCommand() {
    switch (m_AutonomousCommandChooser.getSelected()) {
      case "Backup 1 Meters": 
        System.err.println("Autonomous chooser says backup one meter.");
        return m_swerveDrive.moveToPosition(-1,0);

      case "Backup 2 Meters": 
        System.err.println("Autonomous chooser says backup two meter.");
       return m_swerveDrive.moveToPosition(-2,0);
      
      case "Backup 10 Seconds": 
        System.err.println("Autonomous chooser says backup 10 Seconds meter.");

        return m_swerveDrive.driveForTime(180, 4.0, 10);
      
      case "drive to 1,1 eject, return":
        System.err.println("Autonomous chooser uses a combination of drive to 1, 1 eject, and return.");

        return new SequentialCommandGroup(
            m_swerveDrive.moveToPosition(1, 1),
            m_intake.eject(),
            m_swerveDrive.moveToPosition(0, 0)
          ); 

      case "eject!":
        System.err.println("Autonomous chooser says eject.");
        return m_intake.eject();

      case "drive for time":
        System.err.println("Autonomous chooser says drive for time");
        return new DriveForTime(m_swerveDrive, new Rotation2d().fromDegrees(180), 1.5, 2000);

      case "drive for time swervedrive":
        System.err.println("Autonomous chooser says drive for time using swervedrive ");
        return m_swerveDrive.driveForTime(180, 2.0, 2);

      case "intake for 2 seconds":
        System.err.println("Autonomous chooser says intake for two seconds.");
        return m_intake.intakeForSeconds(2);
      
      case "MoveForwardEjectMoveSideways":
        System.err.println("Autonomous chooser says Move forward for time, eject, and escape.");
        return m_commandFactory.MoveForwardEjectMoveSideways();

      case "BackupRotateMoveEject":
        System.err.println("Autonomous chooser says Backup, rotate, Move, Eject");
        return m_commandFactory.BackupRotateMoveEjectEscape(3, 180 * 2.0 / 90.5 * 185 / 190.0, 3, 0);
      
      case "RotateMoveEject":
        System.err.println("Autonomous chooser says Rotate Move Eject and Move");
        return m_commandFactory.RotateMoveForwardEjectMoveSideways(180 * 2.0 / 90.5, 5, 0);
    
      case "RotateMoveEjectandMove2":
        System.err.println("Autonomous chooser says Rotate Move Eject and Move2");
        return m_commandFactory.RotateMoveForwardEjectMoveSideways(2, 5, 0);
      
      case "RotateMoveEjectandMove3":
        System.err.println("Autonomous chooser says Rotate Move Eject and Move3");
        return m_commandFactory.RotateMoveForwardEjectMoveSideways(2, 5, 0);
    
      case "raise elevator to 12 inches":
        System.err.println("Autonomous chooser says raise the elevator to 12 inches!");
        return m_elevator.moveToHeight(12);
  
      case "rotate for time":
        System.err.println("Autonomous chooser says rotate for time");
        // Rotating for 2 seconds caused us to rotate about 95 degrees
        return m_swerveDrive.rotateForTime(2, 2);

      case "RotateArmTo70":
        System.err.println("Autonomous chooser says rotate arm to 70.");
        return m_intake.rotateToAngle(10.6);
      
      case "RotateTo140":
        System.err.println("Autonomous chooser says rotate to 140");
        return m_swerveDrive.rotateToAngle(140);
        
        
      case "do nothing":
        System.err.println("Autonomous chooser do nothing.");
        return null;

      default: 
        System.err.println("Autonomous chooser has option not addressed.");
        return null;
    }
  }
}
