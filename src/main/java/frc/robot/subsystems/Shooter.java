// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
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

  private double targetRPM = 0.0;

  public Shooter() {
    SparkMaxConfig config = new SparkMaxConfig();
    SparkMaxConfig config2 = new SparkMaxConfig();

      config
      .inverted(true)
      .smartCurrentLimit(40, 40);
      
      config.closedLoop
      .p(0.002)
      .i(0)
      .d(0);

///// wait for matt before testing!!!
    config.alternateEncoder
    .velocityConversionFactor(1)
    .positionConversionFactor(1);
        
// conversion factor could be set to 0.1 right now, so what we believe is 530 is 5300rpm

      config2
      .smartCurrentLimit(40, 40)
      .follow(LeadShooterMotor);


    LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    FollowShooterMotor.configure(config2, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

  }

  public void setShooterSpeed(double speedInRPM) {
    targetRPM = speedInRPM;
    LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    //LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kMAXMotionVelocityControl);

    
  }

  public double getShooterVelocity() {
    return leadEncoder.getVelocity();
  }


  public double shooterVelocityError() {
      return getShooterVelocity() - targetRPM; // actual velocity of lead shooter minus supposed velocity of lead shooter
  }

  public boolean withinShooterError(double wantedError) {
      return Math.abs(shooterVelocityError()) <= wantedError;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Lead Shooter Velocity", getShooterVelocity());
    SmartDashboard.putNumber("Follower Shooter Velocity", FOLLOW_SHOOT_CONTROLLER.getSetpoint());
    SmartDashboard.putNumber("Shooter Error", shooterVelocityError());

    SmartDashboard.putNumber("Shooter Speed", LEAD_SHOOT_CONTROLLER.getSetpoint());

    SmartDashboard.putBoolean("Within Shooter Error", withinShooterError(Constants.Shooter.wantedError));
  }
}
