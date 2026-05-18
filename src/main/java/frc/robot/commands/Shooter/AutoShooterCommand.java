// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoShooterCommand extends Command {
  Shooter shooter;
  double speed;
  Timer timer;
  double spinupDuration;
  boolean timeDuration;


/*
  * Creates a new Shooter Command
  * runs the shooter for a specified duration
*/
  public AutoShooterCommand(Shooter shooter, double speed, double shooterSpinupDuration) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.shooter = shooter;
    this.speed = speed;
    timeDuration = true;
    this.spinupDuration = shooterSpinupDuration;

    addRequirements(shooter);
  }


/*
  * Creates a new PrepShooter Command
  * runs the remaining duration of the autonomous period
*/
  public AutoShooterCommand(Shooter shooter, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.shooter = shooter;
    this.speed = speed;
    timeDuration = false;

    addRequirements(shooter);
  }


  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    timer = new Timer();
    timer.reset();

    if(timeDuration) {
      timer.start();

    }
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    shooter.setShooterDuty(speed);

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
     
    if(timeDuration) {
      shooter.setShooterDuty(0);

    }

  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    if(timeDuration) {
      return timer.get() > spinupDuration;

    }
    else {
      return false;

    }
  }
}
