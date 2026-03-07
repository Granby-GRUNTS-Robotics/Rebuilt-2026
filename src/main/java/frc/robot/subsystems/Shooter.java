// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Shooter extends SubsystemBase {
  /** Creates a new Shooter. */
  private final static SparkMax LeadShooterMotor = new SparkMax(Constants.Motors.SHOOTER_MOTOR_ID_1, MotorType.kBrushless);
  private final static SparkMax FollowShooterMotor = new SparkMax(Constants.Motors.SHOOTER_MOTOR_ID_2, MotorType.kBrushless);     //Change Id once Motor is known

  private static final SparkClosedLoopController LEAD_SHOOT_CONTROLLER = LeadShooterMotor.getClosedLoopController();
  private static final SparkClosedLoopController FOLLOW_SHOOT_CONTROLLER = FollowShooterMotor.getClosedLoopController();  // not used. Follower mirrors lead

    private final RelativeEncoder leadEncoder = LeadShooterMotor.getEncoder(); // built-in NEO encoder


  public Shooter() {
    SparkMaxConfig config = new SparkMaxConfig();
    SparkMaxConfig config2 = new SparkMaxConfig();

      config
      .idleMode(IdleMode.kCoast)
      .inverted(false);

      config.closedLoop
      .p(0.0008)
      .i(0)
      .d(0);
      
      config.closedLoop.maxMotion
      .cruiseVelocity(5000)
      .maxAcceleration(10000)
      .allowedProfileError(50);
  
      config2
      .idleMode(IdleMode.kCoast)
      .inverted(false)
      .follow(LeadShooterMotor);

      config2.closedLoop
      .p(0.0008)
      .i(0)
      .d(0);

    LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    FollowShooterMotor.configure(config2, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

  }

  public void setShooterSpeed(double speedInRPM) {
    //LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kMAXMotionVelocityControl);

    
  }

  public void setShooterDuty(double dooty) {
    //LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    LEAD_SHOOT_CONTROLLER.setSetpoint(dooty, ControlType.kDutyCycle);

    
  }

  public double getShooterVelocity() {
    return leadEncoder.getVelocity();
  }




  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Lead Shooter Velocity", getShooterVelocity());
    SmartDashboard.putNumber("Follower Shooter Velocity", FOLLOW_SHOOT_CONTROLLER.getSetpoint());

    SmartDashboard.putNumber("Shooter Speed", LEAD_SHOOT_CONTROLLER.getSetpoint());

  }
}
