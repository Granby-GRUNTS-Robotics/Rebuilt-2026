// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Climber;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import frc.robot.Constants;
import frc.robot.commands.Climber.Positions.FullUp;
import frc.robot.commands.Climber.Positions.MidTilt;
import frc.robot.commands.Climber.Positions.FullTilt;
import frc.robot.subsystems.ClimbTilt;
import frc.robot.subsystems.Climber;

// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class Extend extends ParallelCommandGroup {
  /** Creates a new Extend. */
  public Extend(ClimbTilt climbTilt, Climber climber) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
      new FullUp(climber), // fully extends the climber up
      new MidTilt(climbTilt) // tilt slightly back to prepare for the next bar
      
      // PullUp command is ran manually after this completes
    );
  }
}
