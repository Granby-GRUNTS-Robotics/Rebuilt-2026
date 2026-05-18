// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Intake;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoIntakeCommand extends Command {
Intake intake;
double speed;
Timer timer; 
double spinupDuration;
boolean timeIntake;


/* 
  * Creates a new Intake Command 
  *runs the intake for a specified duration 
*/
  public AutoIntakeCommand(Intake intake, double intakeSpeed, double intakeDuration) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.intake = intake;
    this.speed = intakeSpeed;
    
    timeIntake = true;
    this.spinupDuration = intakeDuration;

    addRequirements(intake);
  }
/* 
  * Creates a new Intake Command
  * runs the remaining duration of the autonomous period 
*/

  public AutoIntakeCommand(Intake intake, double intakeSpeed) {
    this.intake = intake;
    this.speed = intakeSpeed;

    timeIntake = false;

    addRequirements(intake);

  } 



  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer = new Timer();
    timer.reset();

    if(timeIntake) {
      timer.start();
    }

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    intake.setIntakeDuty(speed);

  }
  

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    if(timeIntake) {
      intake.setIntakeDuty(0);
   
    }

  }
  
  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if(timeIntake) {
        return timer.get() > spinupDuration;
    }
    else {
      return false;
    }  
  }
}
