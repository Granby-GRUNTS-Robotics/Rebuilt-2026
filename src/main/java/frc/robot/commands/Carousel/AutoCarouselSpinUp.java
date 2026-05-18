package frc.robot.commands.Carousel;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Carousel;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoCarouselSpinUp extends Command {
  /** Creates a new IntakeSlowCommand. */
  Carousel carousel;
  double speed;
  Timer timer;
  double spinupDuration;
  boolean timeDuration;


/*
  * Creates a new Feeder Command
  * runs the feeder for a specified duration
*/
    public AutoCarouselSpinUp(Carousel carousel, double speed, double spinupDuration) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.carousel = carousel;
    this.speed = speed;
    timeDuration = true;
    this.spinupDuration = spinupDuration;


    addRequirements(carousel);
  }

/*
 * Creates a new Carousel Command
 * runs the remaining duration of the autonomous period
*/
  public AutoCarouselSpinUp(Carousel carousel, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.carousel = carousel;
    this.speed = speed;

    timeDuration = false;

    addRequirements(carousel);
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

    carousel.setCarouselSpeed(speed);

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    if(timeDuration) {
          carousel.setCarouselSpeed(0);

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
