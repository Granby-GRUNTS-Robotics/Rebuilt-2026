// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.ArrayList;
import java.util.List;

import org.littletonrobotics.junction.Logger;

import frc.robot.commands.MatchCountdown;
import frc.robot.commands.SwerveJoystickCmd;
import frc.robot.subsystems.SwerveSubsystem;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.subsystems.Shooter;

import frc.robot.subsystems.Intake;
import frc.robot.subsystems.IntakeIO.IntakeIO;
import frc.robot.subsystems.IntakeIO.IntakeIOReal;
import frc.robot.subsystems.IntakeIO.IntakeIOSim;
import frc.robot.subsystems.ShooterIO.ShooterIO;
import frc.robot.subsystems.ShooterIO.ShooterIOReal;
import frc.robot.subsystems.ShooterIO.ShooterIOSim;
import frc.robot.subsystems.Carousel;
import frc.robot.subsystems.Feeder;
import frc.robot.subsystems.LimeLight;
import frc.robot.commands.Carousel.CarouselSpinUp;
import frc.robot.commands.Feeder.FeederSpinUp;
import frc.robot.commands.Intake.AutoIntakeCommand;
import frc.robot.commands.Intake.IntakeCommand;
import frc.robot.commands.Shooter.PrepShooter;
import frc.robot.commands.Shooter.ShooterCommand;
import frc.robot.commands.Shooter.AutoShootFuel;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.FlippingUtil;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;

import edu.wpi.first.cameraserver.CameraServer;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.math.geometry.Pose2d;

public class RobotContainer {
  public final SwerveSubsystem swerveSubsystem = new SwerveSubsystem();

  public static final LimeLight limeLight3g = new LimeLight(Constants.Vision.limelightName3g);

  public final Shooter shooter;
  public final Intake intake;
  public static Carousel carousel = new Carousel();
  public static Feeder feeder = new Feeder();

  // Xbox Controller Init
  private final static CommandXboxController xboxController = new CommandXboxController(0);
  private static final GenericHID hid = xboxController.getHID();

  // Joystick Init
  public static final Joystick BUTTON_JOYSTICK = new Joystick(1);

  // Create joystick buttons
  // private static JoystickButton JoyClimb;

  private SendableChooser<Command> autoChooser = new SendableChooser<Command>();
  private final Field2d field = new Field2d();
  private String lastAuto = "";
  private boolean lastFlip = false;

  public RobotContainer() {
  ShooterIO shooterIO;
  IntakeIO intakeIO;

  if (RobotBase.isSimulation()) {
    ShooterIOSim shooterSim = new ShooterIOSim(swerveSubsystem);
    shooterIO = shooterSim;

    intakeIO = new IntakeIOSim(
        swerveSubsystem.getDriveTrainSimulation(),
        shooterSim);
  }
  else {

    shooterIO = new ShooterIOReal();
    intakeIO = new IntakeIOReal();
  }

  shooter = new Shooter(shooterIO);
  intake = new Intake(intakeIO);
  
    swerveSubsystem.setDefaultCommand(new SwerveJoystickCmd(swerveSubsystem, xboxController, Constants.isFieldCentric));

    // Assign joystick button
    // JoyClimb = new JoystickButton(BUTTON_JOYSTICK, 1);

    CameraServer.startAutomaticCapture(0);

    // Register Shooter Named Commands for PathPlanner
    NamedCommands.registerCommand("SustainedHubShot",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.hubShot));
    NamedCommands.registerCommand("FullHopperHubShot",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.hubShot, 4));
    NamedCommands.registerCommand("ShootHubPreload",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.hubShot, 2.7));

    NamedCommands.registerCommand("SustainedRampShot",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.midShot));
    NamedCommands.registerCommand("FullHopperRampShot",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.midShot, 4));
    NamedCommands.registerCommand("ShootRampshotPreload",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.midShot, 2.7));

    NamedCommands.registerCommand("FullHopperTrenchShot",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.trenchShot, 4));
    NamedCommands.registerCommand("ShootTrenchShotPreload",
        new AutoShootFuel(shooter, intake, feeder, carousel, Constants.Shooter.trenchShot, 2.7));

    // Register Intake Commands for PathPlanner
    NamedCommands.registerCommand("SustainedIntake", new AutoIntakeCommand(intake, Constants.Intake.speedFull));
    NamedCommands.registerCommand("TrenchPickup", new AutoIntakeCommand(intake, Constants.Intake.speedFull, 4.0));
    NamedCommands.registerCommand("MidfieldPickup", new AutoIntakeCommand(intake, Constants.Intake.speedFull, 2.7));

    autoChooser.setDefaultOption("None", Commands.none());

    // Automatically populates AutoChooser with all Autos (*.auto files) found in
    // "deploy/pathplanner/autos" directory
    autoChooser = AutoBuilder.buildAutoChooser(); // Defaults to Commands.none() on robot startup    
    
    SmartDashboard.putData("Auto Chooser", autoChooser);
    SmartDashboard.putData("Auto Preview", field);

    PathPlannerLogging.setLogActivePathCallback((poses) -> { field.getObject("Active Path").setPoses(poses); });
    

    SmartDashboard.putData("Respawn Game Pieces", new InstantCommand(() -> swerveSubsystem.spawnFuel()));
    // Configure the trigger bindings
    configureBindings();

    // Start Match Timer
    CommandScheduler.getInstance().schedule(new MatchCountdown(hid));

  }

  public static final class Buttons {
    public static double getWithDeadZone(double value, double threshold) {
      if (Math.abs(value) < threshold) {
        value = 0;
      } 
      else {
        value = (Math.abs(value) - threshold) * (1.0 / (1 - threshold)) * Math.signum(value);
      }

      return value;
    }
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be
   * created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with
   * an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for
   * {@link
   * CommandXboxController
   * Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or
   * {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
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

    ///////////////// SHOOTER COMMANDS \\\\\\\\\\\\\\\\\

    xboxController.leftTrigger().whileTrue(new ShooterCommand(shooter, intake, Constants.Shooter.hubShot));
    xboxController.leftTrigger().whileFalse(new ShooterCommand(shooter, intake, 0));

    xboxController.y().whileTrue(new ShooterCommand(shooter, intake, Constants.Shooter.midShot));
    xboxController.y().whileFalse(new ShooterCommand(shooter, intake, 0));

    xboxController.x().whileTrue(new ShooterCommand(shooter, intake, Constants.Shooter.ladderShot));
    xboxController.x().whileFalse(new ShooterCommand(shooter, intake, 0));

    xboxController.a().whileTrue(new ShooterCommand(shooter, intake, Constants.Shooter.trenchShot));
    xboxController.a().whileFalse(new ShooterCommand(shooter, intake, 0));

    xboxController.rightTrigger().whileTrue(new PrepShooter(intake, feeder, carousel, Constants.Intake.speedSlow, Constants.Feeder.feederSpeed, Constants.Carousel.carouselSpeed));
    xboxController.rightTrigger().whileFalse(new PrepShooter(intake, feeder, carousel, 0, 0, 0));

    // Reverse shooter (only ran if game pieces are stuck)
    xboxController.rightBumper().whileTrue(new ShooterCommand(shooter, intake, Constants.Shooter.reverseShooterSpeed));
    xboxController.rightBumper().whileFalse(new ShooterCommand(shooter, intake, 0));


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
  //////  xboxController.b().whileTrue(new IntakeCommand(intake, Constants.Intake.speedReverse));
  ///////  xboxController.b().whileFalse(new IntakeCommand(intake, 0));

    ///////////////// CAROUSEL COMMANDS \\\\\\\\\\\\\\\\\

    // Reverse carousel (only ran if game pieces are stuck)
    xboxController.rightBumper().whileTrue(new CarouselSpinUp(carousel, Constants.Carousel.carouselReverseSpeed));
    xboxController.rightBumper().whileFalse(new CarouselSpinUp(carousel, 0));

  }

  public void updateAutoPreviewer() {
  Command selected = autoChooser.getSelected();
  List<Pose2d> EMPTY_POSES = new ArrayList<>();
    if (selected == null || selected.getName().equals("InstantCommand")) {
      field.getObject("Selected Auto").setPoses(EMPTY_POSES);
      Logger.recordOutput("AutoTrajectory", new Pose2d[0]);

      lastAuto = null;

      return;
    }

    String autoName = selected.getName();

    boolean flip = DriverStation.getAlliance().isPresent()
        && DriverStation.getAlliance().get() == Alliance.Red;

    if (autoName.equals(lastAuto) && flip == lastFlip) {
      return;
    }

    lastAuto = autoName;
    lastFlip = flip;

    lastAuto = autoName;

    try {
      List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(autoName);
      List<Pose2d> poses = new ArrayList<>();

      for (PathPlannerPath path : paths) {
        if (flip) {
          poses.addAll(path.flipPath().getPathPoses());
        } else {
          poses.addAll(path.getPathPoses());
        }
      }
      
      field.getObject("Selected Auto").setPoses(poses);
      Logger.recordOutput("AutoTrajectory", poses.toArray(new Pose2d[0]));
    } 
    catch (Exception e) {
      System.out.println("Auto preview failed: " + autoName);
      e.printStackTrace();
    }
  }

  public Command getAutonomousCommand() {
    Command selected = autoChooser.getSelected();

    if (selected == null || selected.getName().equals("InstantCommand")) {
      return Commands.none();
    }

    String autoName = selected.getName();

    PathPlannerAuto auto = new PathPlannerAuto(autoName);

return Commands.sequence(
    Commands.runOnce(() -> {
      Pose2d startPose = auto.getStartingPose();

      var alliance = DriverStation.getAlliance();
      if (alliance.isPresent() && alliance.get() == Alliance.Red) {
        FlippingUtil.flipFieldPose(startPose);
      }

      swerveSubsystem.resetPose(startPose);

      if (RobotBase.isSimulation()) {
        swerveSubsystem
            .getDriveTrainSimulation()
            .setSimulationWorldPose(startPose);
      }
    }
  ),
    auto);
  }
}
