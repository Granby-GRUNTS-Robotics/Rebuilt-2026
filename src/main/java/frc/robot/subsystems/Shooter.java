// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.encoder.SplineEncoder;
import com.revrobotics.encoder.config.DetachedEncoderConfig;
import com.revrobotics.spark.SparkAbsoluteEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
//import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;


import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Shooter extends SubsystemBase {
  /** Creates a new Shooter. */
  private final static SparkMax LeadShooterMotor = new SparkMax(Constants.Shooter.SHOOTER_MOTOR_ID_1, MotorType.kBrushless);
  private final static SparkMax FollowShooterMotor = new SparkMax(Constants.Shooter.SHOOTER_MOTOR_ID_2, MotorType.kBrushless);     //Change Id once Motor is known

  private static final SparkClosedLoopController LEAD_SHOOT_CONTROLLER = LeadShooterMotor.getClosedLoopController();
  private static final SparkClosedLoopController FOLLOW_SHOOT_CONTROLLER = FollowShooterMotor.getClosedLoopController();  // not used. Follower mirrors lead

  public Shooter() {
    SparkMaxConfig config = new SparkMaxConfig();
    SparkMaxConfig config2 = new SparkMaxConfig();

      config
      .smartCurrentLimit(40, 0);

      config2
      .inverted(true)
      .follow(LeadShooterMotor);
      

    LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    FollowShooterMotor.configure(config2, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }
}
