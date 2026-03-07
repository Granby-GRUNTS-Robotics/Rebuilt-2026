// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.AprilTag;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import frc.robot.Constants;
import frc.robot.subsystems.LimeLight;
import frc.robot.subsystems.Shooter;

public class LimeRegAim extends Command {
  /** Creates a new LimeRegAim. */
  Shooter shooter;
  LimeLight limelight;
  double angle;
  double ty;
  double speed;

  double distanceInMeters;

  private final InterpolatingDoubleTreeMap rpmMap = new InterpolatingDoubleTreeMap();

 

  public LimeRegAim(Shooter shooter, LimeLight limelight, double speed) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.shooter = shooter;
    this.limelight = limelight;
    this.speed = speed;
    addRequirements(shooter);
    addRequirements(limelight);
   
    rpmMap.put(0.0, 0.0);
    rpmMap.put(0.25, 100.0);
    rpmMap.put(0.75, 200.0);
    rpmMap.put(1.0, 300.0);
    rpmMap.put(1.5, 400.0);
    rpmMap.put(2.0, 500.0);
    rpmMap.put(2.5, 1000.0);

  }

  // Called when the command is initially scheduled.
   @Override
  public void initialize() {
    //NetworkTableInstance.getDefault().getTable("limelight-threeg").getEntry("pipeline").setInteger(2);
    //shooter.setShooterSpeed(speed);
  } 

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double distance = 0.0;

    if (limelight.getTargets())
    {
      ty = NetworkTableInstance.getDefault().getTable("limelight-threeg").getEntry("ty").getDouble(0);
      //distanceInMeters = (Constants.Shooter.height - Constants.Vision.HEIGHT_METERS) / Math.tan(Math.toRadians(Constants.Vision.limelight3Degree + ty));
//      double rpm = ;
      distance = limelight.getDistanceFromHub();//NetworkTableInstance.getDefault().getTable("limelight-threeg").getEntry("targetpose_robotspace").getDouble(1);

      //shooter.setShooterSpeed(rpmMap.get(distance));//distanceToRPM(distanceInMeters));
      //shooter.setShooterSpeed(distance * 100);
      shooter.setShooterSpeed(2000);
    }
    else
    {
      
      //distanceInMeters = 0;
      ty = 0;
      distance = 0.0;
      //shooter.setShooterSpeed(0.0);
      //speed = (-0.658089 * ty) + 167.326; //REGRESS FROM 195(-0.780388 * ty) + 164.93; //Linear Regression Here: angle as a function of distance    (-0.546374 * ty) + 167.129     (-0.591869 * ty) + 168.344        -0.524928 * ty) + 171.346
    }
    
    
    SmartDashboard.putNumber("raw distance", distance);
    SmartDashboard.putNumber("RPM Map", rpmMap.get(distance));
    SmartDashboard.putNumber("Limelight Variable ty", ty);

    SmartDashboard.putNumber("Lime Calculated Distance", distanceInMeters);
    SmartDashboard.putNumber("Lime Calculated Speed", distanceToRPM(distanceInMeters));

  }
  
  public static double calculateDistance(/*double targetHeight, double cameraHeight,*/ double cameraAngle, double tyDegrees) {
    double angleToTarget = Math.toRadians(cameraAngle + tyDegrees);
    SmartDashboard.putNumber("Lime Calculated Speed", angleToTarget);
    double calculation = (1.12395 - 1.0414) / Math.tan(angleToTarget);
    SmartDashboard.putNumber("Estimated Distance", calculation);
    return (1.12395 - 1.0414) / Math.tan(angleToTarget);
   ///// return (targetHeight - cameraHeight) / Math.tan(angleToTarget);
  }

  

  private static double distanceToRPM(double meters) {
    if (meters >= 4.0) { return 6000; }
    if (meters >= 3.5) { return 5500; }
    if (meters >= 3.0) { return 5000; }
    if (meters >= 2.5) { return 4500; }
    if (meters >= 2.0) { return 4000; }
    if (meters >= 1.5) { return 3500; }    
    if (meters >= 1.0) { return 3000; }
    
    return 0;
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    NetworkTableInstance.getDefault().getTable("limelight-threeg").getEntry("pipeline").setInteger(0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;//((Math.abs(Shooter.getAimAbsolutePosition() - angle)) < 2);
  }
}
