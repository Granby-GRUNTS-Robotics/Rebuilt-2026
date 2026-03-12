// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Climber extends SubsystemBase {

  private final static SparkMax LeadClimbMotor = new SparkMax(Constants.Motors.CLIMB_MOTOR_ID_1, MotorType.kBrushless);
  private final static SparkMax FollowClimbMotor = new SparkMax(Constants.Motors.CLIMB_MOTOR_ID_2, MotorType.kBrushless);     //Change Id once Motor is known

  // private static final SparkClosedLoopController LEAD_CLIMB_CONTROLLER = LeadClimbMotor.getClosedLoopController();

    private final RelativeEncoder leadEncoder = LeadClimbMotor.getEncoder(); // built-in NEO encoder

     SparkMaxConfig config = new SparkMaxConfig();
     SparkMaxConfig followerConfig = new SparkMaxConfig();

     SparkClosedLoopController climbPid = LeadClimbMotor.getClosedLoopController();
  /** Creates a new Climber. */
  public Climber() {


   config
    .inverted(false)
    .idleMode(IdleMode.kBrake);
   config.encoder
    .positionConversionFactor(1)
    .velocityConversionFactor(1);
    // Set MAXMotion parameters
   config.closedLoop.maxMotion
    .cruiseVelocity(2200)
    .maxAcceleration(1800)
    .allowedProfileError(3.0);
   /* config.closedLoop
    .pidf(0.04, 0.0, 0.1,0.000);
    //.outputRange(kMinOutput, kMaxOutput);
  */
    followerConfig
    .idleMode(IdleMode.kBrake)
    .follow(LeadClimbMotor);
    

    LeadClimbMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    FollowClimbMotor.configure(followerConfig, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);

    leadEncoder.setPosition(0);
  }

  public void setClimbPosition(double wantedPosition) {
    //ELEVATOR_DIRECTION_ENCODER.setPosition(pos);
    climbPid.setSetpoint(wantedPosition, SparkMax.ControlType.kMAXMotionPositionControl);
  } 

  public void moveClimbPositionManual(double percent) {
    climbPid.setSetpoint(percent, SparkMax.ControlType.kDutyCycle);
  }

  public double getCurrentClimbPosition() {
    return leadEncoder.getPosition();
  }
  

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
        SmartDashboard.putNumber("Climber Position", leadEncoder.getPosition());

  }
}
