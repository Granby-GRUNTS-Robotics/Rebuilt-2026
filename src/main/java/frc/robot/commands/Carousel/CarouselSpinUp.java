package frc.robot.commands.Carousel;

import org.opencv.core.Mat;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Carousel;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class CarouselSpinUp extends Command {
  /** Creates a new IntakeSlowCommand. */
  Carousel carousel;
  Timer timer;

  double timeTracker;
    double initspeed;

  double speed;
  public CarouselSpinUp(Carousel carousel, double initspeed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.carousel = carousel;

    this.speed = initspeed;
    this.initspeed = initspeed;
    addRequirements(carousel);
  }
  
  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    speed = initspeed;

    timeTracker = 0.5;
    carousel.setCarouselSpeed(0);

    this.timer = new Timer();
    timer.reset();
    timer.start();
  
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    carousel.setCarouselSpeed(speed);
    
    if (timer.get() >= timeTracker && speed > 0.0) {
      timeTracker = timeTracker + 0.5; // increment timeTracker by .5 seconds if current time is greater than 0s
      speed = Math.min(speed + 0.01, 0.75);


    }

  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    carousel.setCarouselSpeed(0);
    
    timer.stop();
    timer.reset();


  }

  public String getCarouselSpeedTruncated() {
      return String.format("%.2f", speed);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
