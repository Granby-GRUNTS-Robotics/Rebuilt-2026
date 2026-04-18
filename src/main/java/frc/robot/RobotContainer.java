// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.MatchCountdown;
import frc.robot.commands.SwerveJoystickCmd;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.Carousel;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Shooter;
import frc.robot.commands.Carousel.CarouselSpinUp;
import frc.robot.commands.Feeder.FeederSpinUp;
import frc.robot.commands.Intake.TimedIntake;
import frc.robot.commands.Intake.AutoKeepIntaking;
import frc.robot.commands.Intake.IntakeCommand;
import frc.robot.commands.Shooter.AutoShoot;
import frc.robot.commands.Shooter.MidshotShooterSpinup;
import frc.robot.commands.Shooter.PrepShooter;
import frc.robot.commands.Shooter.ShooterSpinupCommand;
import frc.robot.commands.Shooter.ShorterTrenchSpinup;
import frc.robot.commands.Shooter.TimedShooterSpinup;
import frc.robot.commands.Shooter.TrenchShotSpinup;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.math.geometry.Pose2d;

import java.util.ArrayList;
import java.util.List;
/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */

public class RobotContainer {
  public final SwerveSubsystem swerveSubsystem = new SwerveSubsystem(); 

  public static final LimeLight limeLight3g  = new LimeLight(Constants.Vision.limelightName3g);

  public static Shooter shooter = new Shooter();
//  public static Climber climber = new Climber();
 // public static ClimbTilt climbtilt = new ClimbTilt();
  public static Intake intake = new Intake();
  public static Carousel carousel = new Carousel();
  public static Feeder feeder = new Feeder();
  //public static Foot foot = new Foot(); // rip footer

  
  // Xbox controller
  private final static CommandXboxController xboxController = new CommandXboxController(0);
  private static final GenericHID hid = xboxController.getHID();

  // Joystick
  public static final Joystick BUTTON_JOYSTICK = new Joystick(1);

  // Create joystick buttons
 // private static JoystickButton JoyClimb;
//  private static JoystickButton JoyTilt;


  private final SendableChooser<Command> autoChooser;

  private final Field2d field = new Field2d();
  private String lastAuto = "";
  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    swerveSubsystem.setDefaultCommand(new SwerveJoystickCmd(swerveSubsystem, xboxController, Constants.isFieldCentric));


   // JoyClimb = new JoystickButton(BUTTON_JOYSTICK, 1);

   // JoyTilt = new JoystickButton(BUTTON_JOYSTICK, 2);


    CameraServer.startAutomaticCapture(0);


       // Register Shooter Named Commands
      NamedCommands.registerCommand("AutoShoot", new AutoShoot(shooter, swerveSubsystem, intake, feeder, carousel));
      NamedCommands.registerCommand("TimedShooterSpinup", new TimedShooterSpinup(shooter, intake, feeder, carousel));
      NamedCommands.registerCommand("MidshotShooterSpinup", new MidshotShooterSpinup(shooter, intake, feeder, carousel));
      NamedCommands.registerCommand("ShorterTrenchSpinup", new ShorterTrenchSpinup(shooter, intake, feeder, carousel));
      NamedCommands.registerCommand("TrenchShotSpinup", new TrenchShotSpinup(shooter, intake, feeder, carousel));

      // Register Intake Named Commands
      NamedCommands.registerCommand("AutoKeepIntaking", new AutoKeepIntaking(intake));
      NamedCommands.registerCommand("TimedIntake", new TimedIntake(intake));

      // This Should populate with all Autos (*.auto files) in deploy/pathplanner/autos directory. No need to populate here.
      autoChooser = AutoBuilder.buildAutoChooser("Center Hub Shot"); // Defaults to driving back & shooting 

    SmartDashboard.putData("Auto Chooser", autoChooser);
    SmartDashboard.putData("Auto Preview", field);
    PathPlannerLogging.setLogActivePathCallback((poses) -> {
      field.getObject("Active Path").setPoses(poses);
  });
    // Configure the trigger bindings
     configureBindings();
    
     // start countdown
     CommandScheduler.getInstance().schedule(new MatchCountdown(hid));
  }
  
  public static final class Buttons
  {
    public static double getWithDeadZone(double value, double threshold)
    {
      if (Math.abs(value) < threshold) 
      {
          value = 0;
      }
      else
      {
          value = (Math.abs(value) - threshold) * (1.0 / (1 - threshold)) * Math.signum(value);
      }

      return value;
   }
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
                
              ///////////////// ZERO GYRO \\\\\\\\\\\\\\\\\

    xboxController.start().whileTrue(new InstantCommand(() -> swerveSubsystem.zeroGyro()));
    xboxController.start().whileTrue(new InstantCommand(() -> hid.setRumble(GenericHID.RumbleType.kBothRumble, 1)));
    xboxController.start().whileFalse(new InstantCommand(() -> hid.setRumble(GenericHID.RumbleType.kBothRumble, 0)));


              ///////////////// SLOW MODE TOGGLE \\\\\\\\\\\\\\\\\

    xboxController.button(7).toggleOnTrue(new InstantCommand(() -> swerveSubsystem.toggleSlowMode()));
    xboxController.button(7).whileTrue(new InstantCommand(() -> hid.setRumble(GenericHID.RumbleType.kBothRumble, 1)));
    xboxController.button(7).whileFalse(new InstantCommand(() -> hid.setRumble(GenericHID.RumbleType.kBothRumble, 0)));
          

/*            ///////////////// ROBOT CENTRIC TOGGLE \\\\\\\\\\\\\\\\\
                         
   // xboxController.start().toggleOnTrue(new InstantCommand(() -> swerveSubsystem.toggleFieldCentric()));

*/       


              ///////////////// SHOOTER COMMANDS \\\\\\\\\\\\\\\\\
            
    xboxController.leftTrigger().whileTrue(new ShooterSpinupCommand(shooter, swerveSubsystem, Constants.Shooter.hubShot));
    xboxController.leftTrigger().whileFalse(new ShooterSpinupCommand(shooter, swerveSubsystem, 0));

    xboxController.y().whileTrue(new ShooterSpinupCommand(shooter, swerveSubsystem, Constants.Shooter.midShot));
    xboxController.y().whileFalse(new ShooterSpinupCommand(shooter, swerveSubsystem, 0));

    xboxController.x().whileTrue(new ShooterSpinupCommand(shooter, swerveSubsystem, Constants.Shooter.ladderShot));
    xboxController.x().whileFalse(new ShooterSpinupCommand(shooter, swerveSubsystem, 0));

    xboxController.a().whileTrue(new ShooterSpinupCommand(shooter, swerveSubsystem, Constants.Shooter.trenchShot));
    xboxController.a().whileFalse(new ShooterSpinupCommand(shooter, swerveSubsystem, 0));
   
   
    xboxController.rightTrigger().whileTrue(new PrepShooter(intake, feeder, carousel, Constants.Intake.speedSlow, Constants.Feeder.feederSpeed, Constants.Carousel.carouselSpeed));
    xboxController.rightTrigger().whileFalse(new PrepShooter(intake, feeder, carousel, 0, 0, 0));


    // Reverse shooter (only ran if game pieces are stuck)
    xboxController.rightBumper().whileTrue(new ShooterSpinupCommand(shooter, swerveSubsystem, Constants.Shooter.reverseShooterSpeed));
    xboxController.rightBumper().whileFalse(new ShooterSpinupCommand(shooter, swerveSubsystem, 0));


              ///////////////// FEEDER COMMANDS \\\\\\\\\\\\\\\\\
   
    // Reverse feeder (only ran if game pieces are stuck)
    xboxController.rightBumper().whileTrue(new FeederSpinUp(feeder, Constants.Feeder.feederReverseSpeed));
    xboxController.rightBumper().whileFalse(new FeederSpinUp(feeder, 0));


              ///////////////// INTAKE COMMANDS \\\\\\\\\\\\\\\\\

    xboxController.leftBumper().whileTrue(new IntakeCommand(intake, Constants.Intake.speedFull));
    xboxController.leftBumper().whileTrue(new InstantCommand(() -> Constants.isSlow = true));

    xboxController.leftBumper().whileFalse(new IntakeCommand(intake, 0));
    xboxController.leftBumper().whileFalse(new InstantCommand(() -> Constants.isSlow = false));

    // Reverse intake (only ran if game pieces are stuck)
    xboxController.b().whileTrue(new IntakeCommand(intake, Constants.Intake.speedReverse));
    xboxController.b().whileFalse(new IntakeCommand(intake, 0));

              ///////////////// CAROUSEL COMMANDS \\\\\\\\\\\\\\\\\

    // Reverse carousel (only ran if game pieces are stuck)
    xboxController.rightBumper().whileTrue(new CarouselSpinUp(carousel, Constants.Carousel.carouselReverseSpeed));
    xboxController.rightBumper().whileFalse(new CarouselSpinUp(carousel, 0));

/*            ///////////////// CLIMBER CONTROLS \\\\\\\\\\\\\\\\\ (rip)
    
   // xboxController.povUp().onTrue(new Extend(climbtilt, climber));
   // xboxController.povUp().onTrue(new InstantCommand(() -> Constants.isSlow = true));

   //  xboxController.povDown().onTrue(new PullUp(climbtilt, climber));

   // xboxController.povLeft().onTrue(new AutoClimbDecend(climbtilt, climber));
   // xboxController.povLeft().onTrue(new InstantCommand(() -> Constants.isSlow = false));

 //   xboxController.povRight().onTrue(new InstantCommand(() -> climbtilt.setTiltPosition(Constants.Climber.FULL_TILT)));


    JoyClimb.whileTrue(new JoyClimb(climber, BUTTON_JOYSTICK));
    JoyClimb.onTrue(new InstantCommand(() -> Constants.isSlow = true));

    JoyTilt.whileTrue(new JoyTilt(climbtilt, BUTTON_JOYSTICK));
*/
  }
  public void updateAutoPreviewer() {
    Command selected = autoChooser.getSelected();
    if (selected == null) return;

    String autoName = selected.getName();

    if (autoName.equals(lastAuto)) return;
    lastAuto = autoName;

    try {
        List<PathPlannerPath> paths =
            PathPlannerAuto.getPathGroupFromAutoFile(autoName);

        List<Pose2d> poses = new ArrayList<>();
        for (PathPlannerPath path : paths) {
            poses.addAll(path.getPathPoses());
        }

        field.getObject("Selected Auto").setPoses(poses);

    } catch (Exception e) {
        System.out.println("Auto preview failed: " + autoName);
    }
}

  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return autoChooser.getSelected();
  }


}
