// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AbstractDrivebase;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class DriveForTime extends Command {
  final AbstractDrivebase m_drivebase;
  final double m_percentSpeed;
  final Time m_duration;
  Timer m_timer = new Timer();

  /** Creates a new DriveForTime. */
  public DriveForTime(AbstractDrivebase drivebase, double speed, Time duration) {
    m_drivebase = drivebase;
    m_percentSpeed = speed;
    m_duration = duration;

    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(m_drivebase);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    m_timer.reset();
    m_timer.start();

    m_drivebase.setSpeed(m_percentSpeed);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_drivebase.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if (m_timer.hasElapsed(m_duration)) {
      return true;
    }
    return false;
  }
}
