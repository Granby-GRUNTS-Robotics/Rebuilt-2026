// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Shooter;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.commands.AprilTag.FaceTag;
import frc.robot.commands.AprilTag.LimeRegAim;
import frc.robot.commands.Carousel.CarouselSpinUp;
import frc.robot.commands.Feeder.FeederSpinUp;
import frc.robot.commands.Intake.IntakeSlowCommand;
import frc.robot.subsystems.Carousel;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.SwerveSubsystem;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class AimShooter extends SequentialCommandGroup {
  /** Creates a new AimShooter. */
  public AimShooter(Intake intake, Shooter shooter, SwerveSubsystem swervesubsystem, Feeder feeder, Carousel carousel, LimeLight limelight3g) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
      new FaceTag(swervesubsystem, limelight3g),
            
      new ParallelCommandGroup(
        new LimeRegAim(shooter, limelight3g, Constants.Shooter.speed),
        new IntakeSlowCommand(intake, Constants.Intake.speedSlow)

       // new SpinUpFeederDutyCycle(shooter, Constants.FeederConstants.feederSpeedDutyCycle, true)  
      ),

      // value 1 = vibrate 
      // value 0 = stop vibrating
      /* 
      new InstantCommand(() -> RobotContainer.hid.setRumble(GenericHID.RumbleType.kBothRumble, 1)),
      new InstantCommand(() -> RobotContainer.hid.setRumble(GenericHID.RumbleType.kBothRumble, 0)),
      */
      new ParallelCommandGroup(
        new FeederSpinUp(feeder, Constants.Feeder.Feederspeed),
        new CarouselSpinUp(carousel, Constants.Carousel.Carouselspeed)

      )
    );
  }
}
