// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.ArrayList;
import java.util.List;


import com.ctre.phoenix6.hardware.Pigeon2;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
//import edu.wpi.first.wpilibj.ADXRS450_Gyro;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import frc.robot.Constants;

public class SwerveDrive extends SubsystemBase {
  /** Creates a new ExampleSubsystem. */
  
  SwerveModule frontLeft, frontRight, backLeft, backRight;
  //ADXRS450_Gyro gyro;
  Pigeon2 gyro;
  SwerveDriveKinematics driveKinematics;
  SwerveDriveOdometry odometer;
  Pose2d pose; 
  Field2d m_field;
  private final NetworkTable driveStateTable = NetworkTableInstance.getDefault().getTable("SwerveDriveState");
  private final StructArrayPublisher<SwerveModuleState> driveModuleStates = driveStateTable.getStructArrayTopic("ModuleStates", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> driveModuleTargets = driveStateTable.getStructArrayTopic("ModuleTargets", SwerveModuleState.struct).publish();
  private PIDController rotationPID;


  public SwerveDrive() {
    frontLeft = new SwerveModule(
      Constants.SwerveConstants.FrontLeft.kDrivingMotorCanID,
      Constants.SwerveConstants.FrontLeft.kTurningMotorCanID,
      Constants.SwerveConstants.FrontLeft.kAbsoluteAngleEncoderCanID, 
      Constants.SwerveConstants.FrontLeft.kLocation,
      Constants.SwerveConstants.FrontLeft.kModuleName,
      Constants.SwerveConstants.FrontLeft.kAngleEncoderOffsetRadians,
      Constants.SwerveConstants.FrontLeft.kDrivingMotorReversed);
  
    frontRight = new SwerveModule(
    Constants.SwerveConstants.FrontRight.kDrivingMotorCanID,
    Constants.SwerveConstants.FrontRight.kTurningMotorCanID,
    Constants.SwerveConstants.FrontRight.kAbsoluteAngleEncoderCanID, 
    Constants.SwerveConstants.FrontRight.kLocation,
    Constants.SwerveConstants.FrontRight.kModuleName,
    Constants.SwerveConstants.FrontRight.kAngleEncoderOffsetRadians,
    Constants.SwerveConstants.FrontRight.kDrivingMotorReversed);
  
    backRight = new SwerveModule(
      Constants.SwerveConstants.BackRight.kDrivingMotorCanID,
      Constants.SwerveConstants.BackRight.kTurningMotorCanID,
      Constants.SwerveConstants.BackRight.kAbsoluteAngleEncoderCanID, 
      Constants.SwerveConstants.BackRight.kLocation,
      Constants.SwerveConstants.BackRight.kModuleName,
      Constants.SwerveConstants.BackRight.kAngleEncoderOffsetRadians,
      Constants.SwerveConstants.BackRight.kDrivingMotorReversed);
      
    backLeft = new SwerveModule(
      Constants.SwerveConstants.BackLeft.kDrivingMotorCanID,
      Constants.SwerveConstants.BackLeft.kTurningMotorCanID,
      Constants.SwerveConstants.BackLeft.kAbsoluteAngleEncoderCanID, 
      Constants.SwerveConstants.BackLeft.kLocation,
      Constants.SwerveConstants.BackLeft.kModuleName,
      Constants.SwerveConstants.BackLeft.kAngleEncoderOffsetRadians,
      Constants.SwerveConstants.BackLeft.kDrivingMotorReversed);

    
    driveKinematics = new SwerveDriveKinematics(frontLeft.moduleLocation, frontRight.moduleLocation, backRight.moduleLocation, backLeft.moduleLocation);
    /*SmartDashboard.putNumber("desiredX", 0.0);
    SmartDashboard.putNumber("desiredY", 0.0);

    SmartDashboard.putNumber("X_PID_P", 10.0);
    SmartDashboard.putNumber("X_PID_I", 1.0);
    SmartDashboard.putNumber("X_PID_D", 0.0);

    SmartDashboard.putNumber("Y_PID_P", 10.0);
    SmartDashboard.putNumber("Y_PID_I", 1.0);
    SmartDashboard.putNumber("Y_PID_D", 0.0);

    SmartDashboard.putNumber("Turning_PID_P", 1.0);
    SmartDashboard.putNumber("Turning_PID_I", 0.0);
    SmartDashboard.putNumber("Turning_PID_D", 0.0);
    */
    
    backLeft.resetEncoders();
    backRight.resetEncoders();
    frontLeft.resetEncoders();
    frontRight.resetEncoders();

    gyro = new Pigeon2(Constants.SwerveConstants.kPigeon2Gyro);
    
    // reset the gyroscope, but only after waiting a second to allow
    // it time to recalibrate first
    new Thread(()-> {
      try {
        Thread.sleep(5000);
        resetGyroscope();
      } catch (Exception error) {}
    }).start();
    
    
    odometer = new SwerveDriveOdometry(driveKinematics, new Rotation2d(0), getModulePositions());
    pose = getPose();
    m_field = new Field2d();
    SmartDashboard.putData("Field", m_field);
    
    SmartDashboard.putNumber("Turning_PID_P", 0.01);
    SmartDashboard.putNumber("Turning_PID_I", 0.0);
    SmartDashboard.putNumber("Turning_PID_D", 0.0);


    rotationPID = new PIDController(SmartDashboard.getNumber("Turning_PID_P", 0.1), 0, 0);
    rotationPID.enableContinuousInput(-180, 180);
    rotationPID.setTolerance(2.0);




  }

  // Getters
  public Rotation2d getRobotHeading() {
    return Rotation2d.fromDegrees(Math.IEEEremainder(gyro.getYaw().getValueAsDouble(), 360));
  }

  public SwerveDriveKinematics getSwerveDriveKinematics() {
    return driveKinematics;
  }


  public Pose2d getPose(){
    return odometer.getPoseMeters();
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      frontLeft.getPosition(),
      frontRight.getPosition(),
      backRight.getPosition(),
      backLeft.getPosition()
    };
  }

  // SETTERS:
  public void resetGyroscope() {
    //gyro.reset();
    gyro.setYaw(0);
  }

  public void resetPose(Pose2d pose) {
    odometer.resetPose(pose);
  }

  public void driveSpecificModule(String idString, double velocity, Rotation2d angle) {
    List<SwerveModule> sms = new ArrayList<SwerveModule>(0);
    sms.add(frontLeft);
    sms.add(frontRight);
    sms.add(backRight);
    sms.add(backLeft);

    for (SwerveModule sm : sms) {
      if (sm.idString == idString){
        sm.setState(new SwerveModuleState(velocity, angle));
      } else {
        sm.stop();
      }
    
      //SmartDashboard.putNumber(idString + " set Angle in Degrees:", angle.getDegrees());
      //SmartDashboard.putNumber(idString + " set velocity in m/s:", velocity);
    }
  }
  
  public void stop() {
    frontLeft.stop();
    frontRight.stop();
    backRight.stop();
    backLeft.stop();
  }

  public void setModuleStates(SwerveModuleState[] desiredStates){
    SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, Constants.SwerveConstants.kMaxSpeedMetersPerSecond);
      frontLeft.setState(desiredStates[0]);
      frontRight.setState(desiredStates[1]);
      backRight.setState(desiredStates[2]);
      backLeft.setState(desiredStates[3]);
      
      /*String msg = "Just set module states to:";
      msg += "\n0: " + desiredStates[0].speedMetersPerSecond + "m/s at " + desiredStates[0].angle.getDegrees() + "degrees. "; 
      msg += "\n1: " + desiredStates[1].speedMetersPerSecond + "m/s at " + desiredStates[1].angle.getDegrees() + "degrees. "; 
      msg += "\n2: " + desiredStates[2].speedMetersPerSecond + "m/s at " + desiredStates[2].angle.getDegrees() + "degrees. "; 
      msg += "\n3: " + desiredStates[3].speedMetersPerSecond + "m/s at " + desiredStates[3].angle.getDegrees() + "degrees. "; 
      
      System.err.println(getPose());
      //System.err.print(msg);
      */

  }

  public void xStance() {
    frontLeft.setState(new SwerveModuleState(0.05,new Rotation2d(45)));
    frontRight.setState(new SwerveModuleState(0.05, new Rotation2d(-45)));
    backLeft.setState(new SwerveModuleState(0.05,new Rotation2d(-45)));
    backRight.setState(new SwerveModuleState(0.05,new Rotation2d(45)));
    System.out.println("xStance! Defense wins championships!");
  }

  public void drive(double forwardSpeedMPS, double sideSpeedMPS, double turningSpeedRadPS, boolean fieldOriented) {
    
    // Chassis speeds are robot oriented values - forward speed, left right speed, and turning speed.
    // Set the chassis speeds to xspeed, yspeed, and turning speed OR adjust them if we want speeds relative to the field 
    ChassisSpeeds chassisSpeeds;    
      // Assume we want field oriented operation unless the button is pushed...

      if  (fieldOriented) {
        // Field orientated operation, so adjust values
        chassisSpeeds = new ChassisSpeeds().fromFieldRelativeSpeeds(forwardSpeedMPS, sideSpeedMPS, turningSpeedRadPS, getRobotHeading());
      } else {
        // Robot relative operation
        chassisSpeeds = new ChassisSpeeds(forwardSpeedMPS,sideSpeedMPS,turningSpeedRadPS);
      }
   
    // Set the desired swerve module state for all swerve drives
    SwerveModuleState[] moduleStates = getSwerveDriveKinematics().toSwerveModuleStates(chassisSpeeds);
    setModuleStates(moduleStates);
  }
  
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    odometer.update(getRobotHeading(), getModulePositions());
    m_field.setRobotPose(odometer.getPoseMeters());
    SwerveModuleState[] swervemodulestates = new SwerveModuleState[4];
      swervemodulestates[0] = frontLeft.getRobotRelativeState();
      swervemodulestates[1] = frontRight.getRobotRelativeState();
      swervemodulestates[2] = backRight.getRobotRelativeState();
      swervemodulestates[3] = backLeft.getRobotRelativeState();
    
    SwerveModuleState[] desiredswervemodulestates = new SwerveModuleState[4];
      desiredswervemodulestates[0] = frontLeft.getDesiredState();
      desiredswervemodulestates[1] = frontRight.getDesiredState();
      desiredswervemodulestates[2] = backRight.getDesiredState();
      desiredswervemodulestates[3] = backLeft.getDesiredState();
  
    driveModuleStates.set(swervemodulestates);
    driveModuleTargets.set(desiredswervemodulestates);

    SmartDashboard.putNumber("Robot Heading", getRobotHeading().getDegrees()); 
    SmartDashboard.putNumber("Robot Location X", getPose().getTranslation().getX());
    SmartDashboard.putNumber("Robot Location Y", getPose().getTranslation().getY());
    //SmartDashboard.putNumber(key:"Robot Velocity", 
    

    rotationPID = new PIDController(SmartDashboard.getNumber("Turning_PID_P", 0.1), 0, 0);
    rotationPID.enableContinuousInput(-180, 180);
    rotationPID.setTolerance(2.0);

  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }



  // Commands:

  public Command driveForTime(double headingDegrees, double speedMetersPerSecond, double timeSeconds) {
    return new StartEndCommand(
        () -> {
            Rotation2d heading = Rotation2d.fromDegrees(headingDegrees);
            double xSpeed = heading.getCos() * speedMetersPerSecond;
            double ySpeed = heading.getSin() * speedMetersPerSecond;
            this.drive(xSpeed, ySpeed, 0, false);
        },
        this::stop, 
        this
    ).withTimeout(timeSeconds);
}

  public Command rotateForTime(double speedRadiansPerSecond, double timeSeconds) {
  return new StartEndCommand(
      () -> {
          this.drive(0, 0 , speedRadiansPerSecond, false);
      },
      this::stop, 
      this
  ).withTimeout(timeSeconds);
}

  /**
   * This is based on zero to swerve's command: https://www.youtube.com/watch?v=0Xi9yb1IMyA
   * @param wayPoints a list of tranlation 2ds as way points in meters
   * @param endPose a Pose2d to end at
   * @return
   */
  public Command followTrajectory(List<Translation2d> wayPoints, Pose2d endPose) {
    // 1. Create trajectory settings
    double maxSpeedAllowedMetersPerSecond = 1.5;
    double maxAccelerationAllowedMetersPerSecondSquared = 1.5;

    System.out.println("Starting to create a follow trajectory with inputs of waypoints and end pose:");
    System.out.println(wayPoints);
    System.out.println(endPose);
    
    TrajectoryConfig trajectoryConfig = new TrajectoryConfig(
       maxSpeedAllowedMetersPerSecond,
       maxAccelerationAllowedMetersPerSecondSquared)
       .setKinematics(getSwerveDriveKinematics());

    // 2. Generate the trajectory
      //Example of steps... 
          /*
          Pose2d startPose = new Pose2d(
          new Translation2d(0,0), new Rotation2d().fromDegrees(0));
          wayPoints = List.of(
            //new Translation2d(1.83*1, -1.83),
            //new Translation2d(1.83*2, 0),
            //new Translation2d(1.83*3, -1.83)
          );
          
          Pose2d endPose = new Pose2d(
          new Translation2d(1.83*4,0), new Rotation2d().fromDegrees(0));
          

          System.out.println("Created a trajectory with waypoints");
          System.out.println(wayPoints);
          System.out.println(endPose);
          */ 
     
    Pose2d startPose = getPose();
    System.err.println("About to create trajectory: ");
    System.err.println(startPose);
    System.err.println(wayPoints);
    System.err.println(endPose);
    Trajectory trajectory = TrajectoryGenerator.generateTrajectory(startPose, wayPoints, endPose, trajectoryConfig);
    
    // 3. Define some PID Controllers
    PIDController xPidController = new PIDController(Constants.SwerveConstants.kAutoKpX, 0, 0);
    PIDController yPidController = new PIDController(Constants.SwerveConstants.kAutoKpY, 0, 0);
    TrapezoidProfile.Constraints turningConstraints = new TrapezoidProfile.Constraints(Constants.SwerveConstants.kMaxRotationalSpeedLimitRadiansPerSecond, Constants.SwerveConstants.kMaxRotationalAcceleration);
    ProfiledPIDController turningPidController = new ProfiledPIDController(Constants.SwerveConstants.kAutoKpTheta, 0, 0, turningConstraints);
    turningPidController.enableContinuousInput(-1*Math.PI, Math.PI);
    //xPidController.setP(SmartDashboard.getNumber("X_PID_P", 10.0));
    //yPidController.setP(SmartDashboard.getNumber("Y_PID_P", 10.0));
    //turningPidController.setP(SmartDashboard.getNumber("Turning_PID_P", 1.0));
    xPidController.setP(10.0);
    yPidController.setP(10.0);
    turningPidController.setP(1.0);

    //xPidController.setI(SmartDashboard.getNumber("X_PID_I", 1.0));
    //yPidController.setI(SmartDashboard.getNumber("Y_PID_I", 1.0));
    //turningPidController.setI(SmartDashboard.getNumber("Turning_PID_I", 0.0));
    xPidController.setI(1.0);
    yPidController.setI(1.0);
    turningPidController.setI(0.0);

    //xPidController.setD(SmartDashboard.getNumber("X_PID_D", 0.0));
    //yPidController.setD(SmartDashboard.getNumber("Y_PID_D", 0.0));
    //turningPidController.setD(SmartDashboard.getNumber("Turning_PID_D", 0.0));
    xPidController.setD(0.0);
    yPidController.setD(0.0);
    turningPidController.setD(0.0);

    // 4. Construct the Command
    SwerveControllerCommand swerveDriveCommand = new SwerveControllerCommand(trajectory, this::getPose, this.getSwerveDriveKinematics(), xPidController, yPidController, turningPidController, this::setModuleStates, this);
    System.err.println("Just finished making a follow trajectory command.");
    return new SequentialCommandGroup(
      new InstantCommand(()-> this.resetPose(trajectory.getInitialPose())),
      swerveDriveCommand,
      new InstantCommand(()-> this.stop()));
  }

  /* A factory command that moves to a target pose relative to the robots current location */
  public Command moveToPosition(Pose2d targetPose) {
    return followTrajectory(List.of(), targetPose);
  }
  
  public Command rotateToAngle(double targetAngle) {
    return new RunCommand(() -> {
      double currentHeading = getRobotHeading().getDegrees();
      double rotationSpeed = rotationPID.calculate(currentHeading,targetAngle);
      drive(0,0,rotationSpeed, false);
    }, this).until(rotationPID::atSetpoint).andThen(new InstantCommand(()->drive(0,0,0,false), this));
  }

  /* A factory command that moes to an x, y location relative to the robots current location */
  public Command moveToPosition(double x, double y) {
    //x = SmartDashboard.getNumber("desiredX", 1.0);
    //y = SmartDashboard.getNumber("desiredY", 1.0);

    Pose2d targetPose = new Pose2d(x, y, getRobotHeading());
    List<Translation2d> wayPoints = List.of(
      //new Translation2d(1*x/5.0, 1*y/5.0),
      //new Translation2d(2*x/5.0, 1*y/5.0),
      //new Translation2d(1.0*x/3.0, 1.0*y/3.0),
      //new Translation2d(2.0*x/3.0, 2.0*y/3.0)
    );
    return followTrajectory(wayPoints, targetPose);
  }
  

  
}

