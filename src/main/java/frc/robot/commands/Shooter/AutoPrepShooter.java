// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.commands.Carousel.AutoCarouselSpinUp;
import frc.robot.commands.Carousel.CarouselSpinUp;
import frc.robot.commands.Feeder.AutoFeederSpinUp;
import frc.robot.commands.Feeder.FeederSpinUp;
import frc.robot.commands.Intake.AutoIntake;
import frc.robot.commands.Intake.AutoIntakeCommand;
import frc.robot.commands.Intake.IntakeCommand;
import frc.robot.subsystems.Carousel;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class AutoPrepShooter extends SequentialCommandGroup {
  /** Creates a new AimShooter. */
  public AutoPrepShooter(Intake intake, Feeder feeder, Carousel carousel) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
    
            
/*    ParallelCommandGroup  
        new FaceTag(swervesubsystem, limelight3g),
      
      new ParallelCommandGroup(
        new LimeRegAim(shooter, limelight3g, Constants.Shooter.speed),

        new SpinUpFeederDutyCycle(shooter, Constants.FeederConstants.feederSpeedDutyCycle, true)  
      ),

       value 1 = vibrate 
       value 0 = stop vibrating
       
      new InstantCommand(() -> RobotContainer.hid.setRumble(GenericHID.RumbleType.kBothRumble, 1)),
      new InstantCommand(() -> RobotContainer.hid.setRumble(GenericHID.RumbleType.kBothRumble, 0)),

*/

      
      new ParallelCommandGroup(
        new AutoIntakeCommand(intake, Constants.Intake.speedSlow),
        new AutoFeederSpinUp(feeder, Constants.Feeder.feederSpeed),
        new AutoCarouselSpinUp(carousel, Constants.Carousel.carouselSpeed)

      )
    );
  }
}
