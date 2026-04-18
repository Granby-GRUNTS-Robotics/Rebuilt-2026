// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Feeder;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Feeder;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class TrenchFeederSpinup extends Command {
  /** Creates a new IntakeSlowCommand. */
  Feeder feeder;
  double speed = 0.0;
  Timer timer;

  boolean autonomousFeederActive = false;
  public TrenchFeederSpinup(Feeder feeder, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.feeder = feeder;
    this.speed = speed;
    

    addRequirements(feeder);
  }
  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
  timer = new Timer();
  timer.reset();
  timer.start();
  

  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {

    feeder.setFeederSpeed(speed);
  }

  public boolean autoFeederActive() {
    return autonomousFeederActive;
  }
  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {

    feeder.setFeederSpeed(0);

  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return timer.get() > 4;
  }
}
