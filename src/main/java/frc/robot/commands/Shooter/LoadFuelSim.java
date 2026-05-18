package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;

public class LoadFuelSim extends Command {
   Intake intake;
   Shooter shooter;
   Timer timer;
   Timer shotTimer;

   double speed;
   double duration;
   boolean timeDuration;

  public LoadFuelSim(Shooter shooter, Intake intake, double speed, double duration) {
    this.intake = intake;
    this.shooter = shooter;
    this.speed = speed;
    this.duration = duration;

    this.timeDuration = true;
    
    addRequirements(intake, shooter);
  }

  public LoadFuelSim(Intake intake, Shooter shooter, double speed) {
    this.intake = intake;
    this.shooter = shooter;
    this.speed = speed;

    this.timeDuration = false;

    addRequirements(intake, shooter);
  }

  @Override
  public void initialize() {
    timer = new Timer();
    shotTimer = new Timer();

    timer.reset();
    shotTimer.reset();

    shooter.setShooterDuty(speed);

    shotTimer.start();
    if(timeDuration) {
      timer.start();
    }
  }

  @Override
  public void execute() {
    if (shotTimer.get() >= 0.33) {

      if (intake.transferFuelToShooter()) {
        shooter.loadFuelFromIntake();

        shooter.launchFuel(speed);

      }

      shotTimer.reset();
    }
  }

  @Override
  public void end(boolean interrupted) {
    if (timeDuration) {
      shooter.setShooterDuty(0);
      intake.setIntakeDuty(0);
    }

  }
  @Override
  public boolean isFinished() {
    if(timeDuration){
      return timer.get() >= duration;
    }
    return false;
  }
}