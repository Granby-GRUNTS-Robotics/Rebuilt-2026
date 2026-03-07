// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Climber;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.commands.Climber.Positions.FullDown;
import frc.robot.commands.Climber.Positions.Tilt;
import frc.robot.subsystems.ClimbTilt;
import frc.robot.subsystems.Climber;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class PullUp extends SequentialCommandGroup {
  /** Creates a new PullUp. */
  public PullUp(ClimbTilt climbTilt, Climber climber) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
      // ran after Extend
        new Tilt(climbTilt, Constants.Climber.FULL_TILT), // tilts forward to grab the bar
        new FullDown(climber) // pulls robot up to the next bar
       
        // if bar was missed, extend is run again and then this command
    );
  }
}
