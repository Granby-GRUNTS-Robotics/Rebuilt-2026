// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.SwerveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class ShooterSpinupCommand extends Command {
  Shooter shooter;
  SwerveSubsystem swerve;

  double speed = 0.0;


  /** Creates a new ShooterCommand. */
  public ShooterSpinupCommand(
    Shooter shooter,
    SwerveSubsystem swerve,
    double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.shooter = shooter;
    this.speed = speed;
      
      addRequirements(shooter);
  }



  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    shooter.setShooterDuty(speed);
    SmartDashboard.putBoolean("Shooter Active", true);
    }
  

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    // shooter.setShooterDuty(0); //// test later
        SmartDashboard.putBoolean("Shooter Active", false);


  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
