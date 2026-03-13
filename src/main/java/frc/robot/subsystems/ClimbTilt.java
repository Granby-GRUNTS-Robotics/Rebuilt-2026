// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;


import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;


public class ClimbTilt extends SubsystemBase {  
  private final static SparkMax ClimbTiltMotor = new SparkMax(Constants.Motors.TILT_MOTOR_ID, MotorType.kBrushless);

  private static final SparkClosedLoopController TILT_CONTROLLER = ClimbTiltMotor.getClosedLoopController();
  /** Creates a new Climb_Tilt. */
  private final RelativeEncoder tiltEncoder = ClimbTiltMotor.getEncoder(); // built-in NEO encoder

  public ClimbTilt() {
    SparkMaxConfig tiltconfig = new SparkMaxConfig();

    tiltconfig
      .inverted(false)
      .smartCurrentLimit(40, 40)
      .idleMode(IdleMode.kBrake);

      tiltconfig.closedLoop
      .p(0.002)
      .i(0)
      .d(0.1);
      
      tiltconfig.encoder
      .velocityConversionFactor(1)
      .positionConversionFactor(360.0 / 62.0);


      ClimbTiltMotor.configure(tiltconfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

      tiltEncoder.setPosition(0);
      
  }

  public void setTiltPosition(double wantedPosition) {
    TILT_CONTROLLER.setSetpoint(wantedPosition, ControlType.kPosition);
    SmartDashboard.putNumber("Climber Tilt Wanted Position", wantedPosition);
  }

  public void manualTilt(double wantedPosition) {
    TILT_CONTROLLER.setSetpoint(wantedPosition, ControlType.kDutyCycle);
  }

  public double getTiltPosition(){
    return tiltEncoder.getPosition();

  }
  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Climber Tilt Position", getTiltPosition());
    
  }
}
