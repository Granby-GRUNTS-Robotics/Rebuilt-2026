// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.ArrayList;
import java.util.List;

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
import frc.robot.commands.Intake.AutoIntakeCommand;
import frc.robot.commands.Intake.IntakeCommand;
import frc.robot.commands.Shooter.PrepShooter;
import frc.robot.commands.Shooter.ShooterSpinupCommand;
import frc.robot.commands.Shooter.AutoShooterSpinup;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.wpilibj.DriverStation;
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


public class RobotContainer {
  public final SwerveSubsystem swerveSubsystem = new SwerveSubsystem(); 

  public static final LimeLight limeLight3g  = new LimeLight(Constants.Vision.limelightName3g);

  public static Shooter shooter = new Shooter();
  public static Intake intake = new Intake();
  public static Carousel carousel = new Carousel();
  public static Feeder feeder = new Feeder();

  
  // Xbox Controller Init
  private final static CommandXboxController xboxController = new CommandXboxController(0);
  private static final GenericHID hid = xboxController.getHID();

  // Joystick Init
  public static final Joystick BUTTON_JOYSTICK = new Joystick(1);

  // Create joystick buttons
    // private static JoystickButton JoyClimb;


  private final SendableChooser<Command> autoChooser;

  private final Field2d field = new Field2d();
  private String lastAuto = "";

  public RobotContainer() {

    swerveSubsystem.setDefaultCommand(new SwerveJoystickCmd(swerveSubsystem, xboxController, Constants.isFieldCentric));

    // Assign joystick button
      // JoyClimb = new JoystickButton(BUTTON_JOYSTICK, 1);


    CameraServer.startAutomaticCapture(0);


        // Register Shooter Named Commands for PathPlanner
      NamedCommands.registerCommand("SustainedHubShot", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.hubShot));
      NamedCommands.registerCommand("FullHopperHubShot", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.hubShot, 4));
      NamedCommands.registerCommand("ShootHubPreload", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.hubShot, 2.7));

      NamedCommands.registerCommand("SustainedRampShot", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.midShot));
      NamedCommands.registerCommand("FullHopperRampShot", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.midShot, 4));
      NamedCommands.registerCommand("ShootRampshotPreload", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.midShot, 2.7));

      NamedCommands.registerCommand("FullHopperTrenchShot", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.trenchShot, 4));
      NamedCommands.registerCommand("ShootTrenchShotPreload", new AutoShooterSpinup(shooter, intake, feeder, carousel, Constants.Shooter.trenchShot, 2.7));

        // Register Intake Commands for PathPlanner
      NamedCommands.registerCommand("SustainedIntake", new AutoIntakeCommand(intake, Constants.Intake.speedFull));
      NamedCommands.registerCommand("TrenchPickup", new AutoIntakeCommand(intake, Constants.Intake.speedFull, 4.0));
      NamedCommands.registerCommand("MidfieldPickup", new AutoIntakeCommand(intake, Constants.Intake.speedFull, 2.7));


      // Automatically populates AutoChooser with all Autos (*.auto files) found in "deploy/pathplanner/autos" directory
      autoChooser = AutoBuilder.buildAutoChooser(); // Defaults to Commands.none() on robot startup
      

    SmartDashboard.putData("Auto Chooser", autoChooser);
    SmartDashboard.putData("Auto Preview", field);
    PathPlannerLogging.setLogActivePathCallback((poses) -> {
      field.getObject("Active Path").setPoses(poses);
  });
    // Configure the trigger bindings
     configureBindings();
    
     // Start Match Timer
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

    public String trenchShotAutoSelect() {
      DriverStation.getRawAllianceStation();

        if((DriverStation.getRawAllianceStation().equals(AllianceStationID.Blue1) || 
            DriverStation.getRawAllianceStation().equals(AllianceStationID.Red3))) {
          return "No Delay - Right Trench Auto";
      }
      else if ((DriverStation.getRawAllianceStation().equals(AllianceStationID.Blue3) || 
                DriverStation.getRawAllianceStation().equals(AllianceStationID.Red1))) {
          return "No Delay - Left Trench Auto";
      }

      else {
          return "Center Hub Shot";
      }
    }

  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return autoChooser.getSelected();
  }


}
