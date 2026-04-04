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

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Feeder extends SubsystemBase {

   private final static SparkMax FeederMotor = new SparkMax(Constants.Motors.FEEDER_MOTOR, MotorType.kBrushless);

  private static final SparkClosedLoopController FEEDER_CONTROLLER = FeederMotor.getClosedLoopController();

    private final RelativeEncoder FeederEncoder = FeederMotor.getEncoder(); // built-in NEO encoder
  /** Creates a new Feeder. */
  public Feeder() {
    SparkMaxConfig config = new SparkMaxConfig();

    config
      .inverted(false)
      .smartCurrentLimit(40, 40);
      
      config.closedLoop
      .p(0.002)
      .i(0)
      .d(0);

      FeederMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  public void setFeederSpeed(double speedInRPM) {
    FEEDER_CONTROLLER.setSetpoint(speedInRPM, ControlType.kDutyCycle);  
    
    Constants.Feeder.feederActive = speedInRPM != 0;
  }
  

  public double getFeederVelocity() {
    return FeederEncoder.getVelocity();
  }

  @Override
  public void periodic() {
        SmartDashboard.putNumber("Feeder Velocity", getFeederVelocity());

    SmartDashboard.putBoolean("Feeder Active", Constants.Feeder.feederActive);

    //Mr Collen's start changes to show PID on smartdashboard.  This should be commented out when not testing PID..I think that is best
    Constants.Feeder.feederSpeed = SmartDashboard.getNumber("Feeder Speed", 0.55);

    // This method will be called once per scheduler run
  }
}
