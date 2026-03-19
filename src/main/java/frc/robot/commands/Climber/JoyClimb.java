// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Climber;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Climber;

public class JoyClimb extends Command {
  /** Creates a new JoyClimb. */
  Climber  climber;
  Joystick joystick;
  public JoyClimb(Climber climber, Joystick joystick) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.climber = climber;
    this.joystick = joystick;
    addRequirements(climber);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

  climber.moveClimbPositionManual(joystick.getY() * 0.4);

  /* limit climber movement (not needed?)
  if(climber.getCurrentClimbPosition() >= (Constants.Climber.HOME_POSITION - 8) && climber.getCurrentClimbPosition() <= (Constants.Climber.FULL_UP_POSITION + 8)) {
    climber.moveClimbPositionManual(joystick.getY() * 1);
  }

  else if(climber.getCurrentClimbPosition() <= (Constants.Climber.FULL_UP_POSITION + 8)) {

      climber.setClimbPosition(Constants.Climber.FULL_UP_POSITION - 3);
  }


  else if(climber.getCurrentClimbPosition() >= (Constants.Climber.HOME_POSITION - 8)) {

      climber.setClimbPosition(Constants.Climber.HOME_POSITION + 3);
  } 
  */  
}

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    climber.moveClimbPositionManual(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
