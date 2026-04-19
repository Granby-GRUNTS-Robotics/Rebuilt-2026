// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;

import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.Carousel;
import frc.robot.Constants;

public class AutoShooterSpinup extends ParallelCommandGroup {
  /** Creates a new TimedShooterSpinup. */
  public AutoShooterSpinup(
      Shooter shooter,
      Intake intake,
      Feeder feeder,
      Carousel carousel,
      double shooterSpeed,
      double spinupDuration) {

    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
      addCommands(
        new AutoSpinupShooterCommand(shooter, shooterSpeed, spinupDuration),

        new AutoPrepShooter(
            intake,
            feeder,
            carousel,
            Constants.Intake.speedReverse,
            Constants.Feeder.feederSpeed,
            Constants.Carousel.carouselSpeed,

            spinupDuration
          )
        );
      }

  public AutoShooterSpinup(
      Shooter shooter,
      Intake intake,
      Feeder feeder,
      Carousel carousel,

      double shooterSpeed
    ) {

    // Add your commands in the addCommands() call
    addCommands(
        new AutoSpinupShooterCommand(shooter, shooterSpeed),

          new AutoPrepShooter(
            intake,
            feeder,
            carousel,
            Constants.Intake.speedReverse,
            Constants.Feeder.feederSpeed,
            Constants.Carousel.carouselSpeed
          )
    );
    
  }
}
