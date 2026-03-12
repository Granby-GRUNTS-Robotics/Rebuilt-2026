// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.Climber.Auto;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.Climber.Positions.FullUp;
import frc.robot.commands.Climber.Positions.Home;
import frc.robot.commands.Climber.Positions.HomeTilt;
import frc.robot.commands.Climber.Positions.MidTilt;
import frc.robot.subsystems.ClimbTilt;
import frc.robot.subsystems.Climber;
// NOTE:  Consider using this command inline, rather than writing a subclass.  For more
// information, see:
// https://docs.wpilib.org/en/stable/docs/software/commandbased/convenience-features.html
public class AutoClimbDecend extends SequentialCommandGroup {
  /** Creates a new AutoClimb. */
    

  public AutoClimbDecend(ClimbTilt climbTilt, Climber climber) {
    // Add your commands in the addCommands() call, e.g.
    // addCommands(new FooCommand(), new BarCommand());
    addCommands(
    
      new FullUp(climber), // fully extends the climber up
      new HomeTilt(climbTilt),
      new Home(climber)


    );
  }
}
