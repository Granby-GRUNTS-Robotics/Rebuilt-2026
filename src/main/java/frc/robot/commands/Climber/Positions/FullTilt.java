// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Climber.Positions;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ClimbTilt;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class FullTilt extends Command {
  /** Creates a new Tilt. */
    ClimbTilt climber;
  public FullTilt(ClimbTilt climber) {
    this.climber = climber;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(climber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    climber.setTiltPosition(Constants.Climber.FULL_TILT);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {climber.setTiltPosition(Constants.Climber.FULL_TILT);}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return (Math.abs(Constants.Climber.FULL_TILT - climber.getTiltPosition()) <= 3);
  }
}
