package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;

import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Carousel;
import frc.robot.Constants;

public class AutoShootFuel extends SequentialCommandGroup {

  public AutoShootFuel(
      Shooter shooter,
      Intake intake,
      Feeder feeder,
      Carousel carousel,
      double shooterSpeed,
      double spinupDuration) {

    if (RobotBase.isReal()) {
      addCommands(
          new ParallelCommandGroup(
              new AutoShooterCommand(shooter, shooterSpeed, spinupDuration),
              new AutoPrepShooter(
                  intake,
                  feeder,
                  carousel,
                  Constants.Intake.speedReverse,
                  Constants.Feeder.feederSpeed,
                  Constants.Carousel.carouselSpeed,
                  spinupDuration)));
    } 
    else {
      addCommands(
          new LoadFuelSim(
              shooter,
              intake,
              shooterSpeed,
              spinupDuration));
    }
  }

  public AutoShootFuel(
      Shooter shooter,
      Intake intake,
      Feeder feeder,
      Carousel carousel,
      double shooterSpeed) {

    if (RobotBase.isReal()) {
      addCommands(
          new ParallelCommandGroup(
              new AutoShooterCommand(shooter, shooterSpeed),
              new AutoPrepShooter(
                  intake,
                  feeder,
                  carousel,
                  Constants.Intake.speedReverse,
                  Constants.Feeder.feederSpeed,
                  Constants.Carousel.carouselSpeed)));     
    } 
    else {
      addCommands(
          new LoadFuelSim(
              shooter,
              intake,
              shooterSpeed,
              1.5));
    }
  }
}