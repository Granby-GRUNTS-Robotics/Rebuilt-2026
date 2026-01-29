// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;


import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Shooter extends SubsystemBase {
  /** Creates a new Shooter. */
  private final static SparkMax LeadShooterMotor = new SparkMax(Constants.Shooter.SHOOTER_MOTOR_ID_1, MotorType.kBrushless);
  private final static SparkMax FollowShooterMotor = new SparkMax(Constants.Shooter.SHOOTER_MOTOR_ID_1, MotorType.kBrushless);     //Change Id once Motor is known

  private static final SparkClosedLoopController LEAD_SHOOT_CONTROLLER = LeadShooterMotor.getClosedLoopController();
  private static final SparkClosedLoopController FOLLOW_SHOOT_CONTROLLER = FollowShooterMotor.getClosedLoopController();  // not used. Follower mirrors lead

  SparkMaxConfig config = new SparkMaxConfig();
  public Shooter() {
        FollowShooterMotor.setFollow(LeadShooterMotor, false);   //Left is followed by Right
   
    LeadShooterMotor.setSmartCurrentLimit(40);
    FollowShooterMotor.setSmartCurrentLimit(40);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
