// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.AbstractDrivebase;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;


/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TurnForDegrees extends Command {
  final AbstractDrivebase m_drivebase;
  final double m_percentSpeed;
  final Angle m_degsToTurn;

  

  Angle m_endHeading;
  Angle m_currentHeading;
  
  /** Creates a new TurnForDegrees. */
  public TurnForDegrees(AbstractDrivebase drivebase, double speed, Angle degsToTurn) {
    m_drivebase = drivebase;
    m_percentSpeed = speed;
    m_degsToTurn = degsToTurn;
    
    addRequirements(m_drivebase);
    // Use addRequirements() here to declare subsystem dependencies.
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    
    if (m_degsToTurn.in(Degrees) > 0){
       m_drivebase.tankDrive(m_percentSpeed, -m_percentSpeed);
    }
    else {
       m_drivebase.tankDrive(-m_percentSpeed, m_percentSpeed);
    }
   

    // Getting Initial Heading
    m_currentHeading = m_drivebase.getHeading();

   m_endHeading = m_drivebase.getHeading().plus(m_degsToTurn); 

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    m_currentHeading = m_drivebase.getHeading();
    
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_drivebase.stop();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if (m_currentHeading.isEquivalent(m_endHeading)){
      return true;
    }
      
    
    return false;
  }
}
