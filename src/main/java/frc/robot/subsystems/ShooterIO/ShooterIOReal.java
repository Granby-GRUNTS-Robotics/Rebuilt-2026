// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.ShooterIO;

import frc.robot.Constants;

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


public class ShooterIOReal implements ShooterIO {
  /** Creates a new Shooter. */
  private final static SparkMax LeadShooterMotor = new SparkMax(Constants.Motors.SHOOTER_MOTOR_ID_1, MotorType.kBrushless);
  private final static SparkMax FollowShooterMotor = new SparkMax(Constants.Motors.SHOOTER_MOTOR_ID_2, MotorType.kBrushless);     //Change Id once Motor is known

  private static final SparkClosedLoopController LEAD_SHOOT_CONTROLLER = LeadShooterMotor.getClosedLoopController();
  
    private final RelativeEncoder leadEncoder = LeadShooterMotor.getEncoder(); // built-in NEO encoder

    private final double defaultP = 0.0008;
    private final double defaultI = 0.0;
    private final double defaultD = 0.0;


  public ShooterIOReal() {
    SparkMaxConfig config = new SparkMaxConfig();
    SparkMaxConfig config2 = new SparkMaxConfig();
    

      config
      .idleMode(IdleMode.kCoast)
      .inverted(false);

      config.closedLoop
      .p(defaultP)
      .i(defaultI)
      .d(defaultD); 

      config2
      .follow(LeadShooterMotor);

    LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    FollowShooterMotor.configure(config2, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

  }

  public void setShooterSpeed(double speedInRPM) {

    LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    
  }

  public void setShooterDuty(double percentOut) {
    LEAD_SHOOT_CONTROLLER.setSetpoint(percentOut, ControlType.kDutyCycle);
  }

  public double getShooterVelocity() {
    return leadEncoder.getVelocity();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Shooter Velocity", getShooterVelocity());
  }

  @Override
  public void stop() {
    LeadShooterMotor.stopMotor();
    FollowShooterMotor.stopMotor();
  }

  @Override
  public double getShooterCurrent() {
    return LeadShooterMotor.getOutputCurrent()
        + FollowShooterMotor.getOutputCurrent();
  }

  @Override
  public boolean launchFuel(double distance) {
    return false;
  }

  @Override
  public void loadFuelFromIntake() {
    
  }
}
