// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.SwerveSubsystem;

public class SwerveJoystickCmd extends Command {
  /** Creates a new SwerveJoystickCmd. */
  private final SwerveSubsystem swerveSubsystem;
  private boolean fieldOrientedFunction;
  ////XboxController xbox;  //TCXbox
  CommandXboxController xbox;  //TCXbox

  double maxSpeedMPS;
  double maxAngularRPS;
  SlewRateLimiter xLimiter, yLimiter, turnLimiter;

  double red;
  double green;
  double blue;

  static boolean rev;

  //public SwerveJoystickCmd(SwerveSubsystem swerveSubsystem, XboxController xboxController,    //TCXbox
  public SwerveJoystickCmd(SwerveSubsystem swerveSubsystem, CommandXboxController xboxController,   //TCXbox
  boolean fieldOrientedFunction) {
    // Use addRequirements() here to declare subsystem dependencies.
      
    this.swerveSubsystem = swerveSubsystem;
    this.fieldOrientedFunction = fieldOrientedFunction;
    this.xbox = xboxController;
    this.xLimiter = new SlewRateLimiter(Constants.MAX_SPEED_MPS);
    this.yLimiter = new SlewRateLimiter(Constants.MAX_ANGULAR_SPEED_PER_SEC * .6);
    this.turnLimiter = new SlewRateLimiter(Constants.MAX_ANGULAR_SPEED_PER_SEC);

    maxSpeedMPS = Constants.TELEOP_MAX_SPEED_MPS;
    maxAngularRPS = Constants.TELEOP_MAX_ANGULAR_SPEED_PER_SEC;

    addRequirements(swerveSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    red = 0.0;
    green = 0.5;
    blue = 0.5;
    rev = false;
  }

  @Override
  public void execute() {
    // Set driving joystick deadzones
      double ySpeed = RobotContainer.Buttons.getWithDeadZone(-xbox.getLeftX(), 0.13);
      double xSpeed = RobotContainer.Buttons.getWithDeadZone(-xbox.getLeftY(), 0.13);

      double directionSpeed = RobotContainer.Buttons.getWithDeadZone(-xbox.getRawAxis(2), 0.13);

    // Set joystick locking deadzone
    double lockDeadband = 0.16;
    boolean driverTryingToMove = Math.abs(xSpeed) > lockDeadband || Math.abs(ySpeed) > lockDeadband || Math.abs(directionSpeed) > lockDeadband;  
   
    boolean shouldLockForShooting;
    
    if(RobotBase.isSimulation()) {
       shouldLockForShooting = false; 
    }
    else {
      shouldLockForShooting = xbox.leftTrigger().getAsBoolean();
    }

    boolean shootingLockActive = shouldLockForShooting && !driverTryingToMove;

    SmartDashboard.putNumber("Lock Check X", xSpeed);
    SmartDashboard.putNumber("Lock Check Y", ySpeed);
    SmartDashboard.putNumber("Lock Check Turn", directionSpeed);
    SmartDashboard.putBoolean("Driver Trying To Move", driverTryingToMove);
    SmartDashboard.putBoolean("Shoot Lock Requested", shouldLockForShooting);
    SmartDashboard.putBoolean("Shooting Lock Active", shootingLockActive);

      if (driverTryingToMove) {
          rev = true;
      }
      else {
          rev = false;
      }
  
      if (shouldLockForShooting && !driverTryingToMove) {
          swerveSubsystem.shootingDirectionLock();
          return;
      }
  
      xSpeed = xLimiter.calculate(xSpeed) * maxSpeedMPS;
      ySpeed = yLimiter.calculate(ySpeed) * maxSpeedMPS;
      directionSpeed = turnLimiter.calculate(directionSpeed) * maxAngularRPS;
  
      if (Math.abs(xSpeed) + Math.abs(ySpeed) > .01)
          //directionSpeed = (directionSpeed * 2 - swerveSubsystem.getZSpeed());
          directionSpeed = turnLimiter.calculate(directionSpeed) * maxAngularRPS;
      if (Constants.isSlow == true) {
        
          xSpeed /= 1.3;
          ySpeed /= 1.3;
          directionSpeed /= 2.5;
          red = 0.0;
          green = 0.7;
          blue = 0.0;
      } 
      else {
          xSpeed *= 1.1;
          ySpeed *= 1.1;
          red = 0.7;
          green = 0.0;
          blue = 0.0;
      }
  
      ChassisSpeeds chassisSpeeds;

      SmartDashboard.putBoolean("Field Centric Enabled", fieldOrientedFunction);
      SmartDashboard.putBoolean("Slow Mode Enabled", Constants.isSlow);

      if (fieldOrientedFunction) {
          chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, directionSpeed, swerveSubsystem.getRotation2d());
  
          SmartDashboard.putNumber("xSpeed", xSpeed);
          SmartDashboard.putNumber("ySpeed", ySpeed);
          SmartDashboard.putNumber("directionSpeed", directionSpeed);
      }
      else {
          chassisSpeeds = new ChassisSpeeds(xSpeed, ySpeed, directionSpeed);
      }
  
      swerveSubsystem.driveRobotRelative(chassisSpeeds);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    swerveSubsystem.stopModules();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}