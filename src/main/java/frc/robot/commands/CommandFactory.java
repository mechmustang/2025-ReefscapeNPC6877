package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.SwerveDrive;

public class CommandFactory {
    private final Elevator m_elevator;
    private final Intake m_intake;
    private final SwerveDrive m_swerveDrive; 
    
    public CommandFactory(SwerveDrive p_SwerveDrive, Elevator p_elevator, Intake p_Intake) {
        m_swerveDrive = p_SwerveDrive;
        m_intake = p_Intake;
        m_elevator = p_elevator;
    }

    public Command MoveForwardEjectMoveSideways() {
        return new SequentialCommandGroup(
            m_swerveDrive.driveForTime(0, 1.0, 3), // Move at 0° for 3 sec
            new WaitCommand(1.0), // Wait 1 sec
            m_intake.eject(), // Eject for 0.75 sec
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.driveForTime(100, 1.0, 2), // Move at 100° for 2 sec
            new InstantCommand(() -> m_swerveDrive.stop()) // Ensure robot stops
        );
    }
    
    public Command BackupRotateMoveEjectEscape(double backupTime, double rotateTime, double forwardTime, double escapeTime){
        return new SequentialCommandGroup(
            m_swerveDrive.driveForTime(180, 1.0, backupTime), // Move at 180° for __ sec
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.rotateForTime(2.0, rotateTime),
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.driveForTime(0, 1.0, forwardTime), // Move at 0° for 3 sec
            m_intake.rotateToAngle(15.6),
            new WaitCommand(1.0), // Wait 1 sec
            m_intake.eject(), // Eject for 0.75 sec
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.driveForTime(90, 1.0, escapeTime), // Move at 100° for 2 sec
            new InstantCommand(() -> m_swerveDrive.stop()) // Ensure robot stops
        );
    }

    public Command RotateMoveForwardEjectMoveSideways(double rotateTime, double forwardTime, double escapeTime) {
        return new SequentialCommandGroup(
            m_swerveDrive.rotateForTime(2.0, rotateTime),
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.driveForTime(0, 1.0, forwardTime), // Move at 0° for 3 sec
            new WaitCommand(1.0), // Wait 1 sec
            m_intake.eject(), // Eject for 0.75 sec
            new WaitCommand(1.0), // Wait 1 sec
            m_swerveDrive.driveForTime(100, 1.0, escapeTime), // Move at 100° for 2 sec
            new InstantCommand(() -> m_swerveDrive.stop()) // Ensure robot stops
        );
    }

    public Command moveAndEject(Pose2d targetPosition, double targetHeight, double targetAngle) {
        return new SequentialCommandGroup(
            new ParallelCommandGroup(
                m_swerveDrive.moveToPosition(targetPosition),
                new SequentialCommandGroup(
                    m_elevator.moveToHeight(targetHeight),
                    m_intake.rotateToAngle(targetAngle)
                )
            ),
            new WaitCommand(1.0),
            m_intake.eject()
        );
    }
    
}