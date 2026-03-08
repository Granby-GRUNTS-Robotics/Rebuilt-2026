// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants;
import frc.robot.commands.AprilTag.FaceTag;
import frc.robot.commands.AprilTag.LimeRegAim;
import frc.robot.commands.SwerveJoystickCmd;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.Carousel;
import frc.robot.subsystems.ClimbTilt;
import frc.robot.subsystems.Climber;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.Foot;
import frc.robot.subsystems.Intake;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Shooter;
import frc.robot.commands.AprilTag.LimelightShootNote;
import frc.robot.commands.Carousel.CarouselSpinUp;
import frc.robot.commands.Climber.Extend;
import frc.robot.commands.Climber.PullUp;
import frc.robot.commands.Climber.Positions.Home;
import frc.robot.commands.Intake.IntakeCommand;
import frc.robot.commands.Shooter.PrepShooter;
import frc.robot.commands.Shooter.ShooterSpinupCommand;
import pabeles.concurrency.ConcurrencyOps.Reset;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.cscore.HttpCamera;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */

public class RobotContainer {
  public static final LimeLight limeLight3g  = new LimeLight(Constants.Vision.limelightName3g);

  public static Shooter shooter = new Shooter();
  public static ClimbTilt climbtilt = new ClimbTilt();
  public static Intake intake = new Intake();
  public static Carousel carousel = new Carousel();
  public static Feeder feeder = new Feeder();
  public static Foot foot = new Foot(); // rip footer

  public static Climber climber = new Climber();
  
  // Xbox controller
  private final static CommandXboxController xboxController = new CommandXboxController(0);
  public static final GenericHID hid = xboxController.getHID();

  // Joystick buttons
  public static final Joystick BUTTON_JOYSTICK = new Joystick(1);
  /*
  swerveSubsystem
  public static JoystickButton IntakeAlgaeButton;
  public static JoystickButton OuttakeAlgaeButton;

  public static JoystickButton ArmLevelOne;
  public static JoystickButton ArmLevelTwo;
  public static JoystickButton ArmLevelThree;
  
  */


// Create joystick buttons
  public static JoystickButton MoveElevator;
  public static JoystickButton MoveCoralArm;
  public static JoystickButton FaceTag;
  public static JoystickButton BrakeClimber;
  public static JoystickButton MoveClimber;
  public static JoystickButton AutoCenter;

  public final SwerveSubsystem swerveSubsystem = new SwerveSubsystem(); 

  private final SendableChooser<Command> autoChooser;

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(Constants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {

    swerveSubsystem.setDefaultCommand(new SwerveJoystickCmd(swerveSubsystem, xboxController, Constants.isFieldCentric));

    BrakeClimber = new JoystickButton(BUTTON_JOYSTICK, 5);
    MoveCoralArm = new JoystickButton(BUTTON_JOYSTICK, 7);

    MoveElevator = new JoystickButton(BUTTON_JOYSTICK, 1);
    MoveClimber = new JoystickButton(BUTTON_JOYSTICK, 2);


    Constants.isSlow = true;


    CameraServer.startAutomaticCapture(0);


    //Face April Tag Button (Might be spagehhti)

    FaceTag = new JoystickButton(BUTTON_JOYSTICK, 10);

       // Register Named Commands
      //NamedCommands.registerCommand("AutoZero",  swerveSubsystem.autoZero());

    ///  NamedCommands.registerCommand("AutoPlaceCoralTwo", new AutoPlaceCoralOne(elevator, coralArm,  coralControl));
    ///  NamedCommands.registerCommand("AutoPlaceCoralThree", new AutoPlaceCoralTwo(elevator, coralArm,  coralControl));
    ///  NamedCommands.registerCommand("AutoPlaceCoralFour", new AutoPlaceCoralThreeAuto(elevator, coralArm,  coralControl));
      
    ///  NamedCommands.registerCommand("BackupCoral", new BackupCoralThree(coralControl));

    ///  NamedCommands.registerCommand("PlaceCoral", new PlaceCoral(coralControl));

    ///  NamedCommands.registerCommand("CoralPickup", new CoralPickup(elevator, coralArm,  coralControl));

    // Configure the trigger bindings
    configureBindings();

      // This Should populate with all Autos (*.aut%o files) in deploy/pathplanner/autos directory. No need to populate here.
      autoChooser = AutoBuilder.buildAutoChooser();

      // Default auto will be `Commands.none()`
    SmartDashboard.putData("Auto Chooser", autoChooser);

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

    xboxController.start().whileTrue(new InstantCommand(() -> swerveSubsystem.zeroGyro())); // 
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
            
    xboxController.leftTrigger().whileTrue(new ShooterSpinupCommand(shooter, Constants.Shooter.hubShot));
    xboxController.leftTrigger().whileFalse(new ShooterSpinupCommand(shooter, 0));

    xboxController.y().whileTrue(new ShooterSpinupCommand(shooter, Constants.Shooter.midShot));
    xboxController.y().whileFalse(new ShooterSpinupCommand(shooter, 0));

    xboxController.a().whileTrue(new ShooterSpinupCommand(shooter, Constants.Shooter.farShot));
    xboxController.a().whileFalse(new ShooterSpinupCommand(shooter, 0));

    xboxController.rightTrigger().whileTrue(new PrepShooter(intake, feeder, carousel));
    

              ///////////////// INTAKE COMMANDS \\\\\\\\\\\\\\\\\

    xboxController.leftBumper().toggleOnTrue(new IntakeCommand(intake, Constants.Intake.speedFull));
    xboxController.leftBumper().toggleOnFalse(new IntakeCommand(intake, 0));

    // Reverse carousel (only if game pieces are stuck)
    xboxController.b().whileTrue(new CarouselSpinUp(carousel, Constants.Carousel.carouselReverseSpeed));
    xboxController.b().whileFalse(new CarouselSpinUp(carousel, 0));


              ///////////////// CLIMBER CONTROLS \\\\\\\\\\\\\\\\\
    
    xboxController.povUp().onTrue(new Extend(climbtilt, climber));
    xboxController.povDown().onTrue(new PullUp(climbtilt, climber));

    xboxController.povLeft().onTrue(new InstantCommand(() -> climbtilt.setTiltPosition(Constants.Climber.MID_TILT)));
    xboxController.povRight().onTrue(new InstantCommand(() -> climbtilt.setTiltPosition(Constants.Climber.FULL_TILT)));

    xboxController.rightBumper().onTrue(new Home(climber));
    xboxController.rightBumper().onTrue(new InstantCommand(() -> climbtilt.setTiltPosition(Constants.Climber.HOME_POSITION)));

  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */

  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return autoChooser.getSelected();
  }
}
