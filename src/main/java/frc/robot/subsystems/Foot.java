/*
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

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Foot extends SubsystemBase {

    private final static SparkMax FootMotor = new SparkMax(Constants.Motors.FOOT_MOTOR, MotorType.kBrushless);

    private static final SparkClosedLoopController FOOTER_CONTROLLER = FootMotor.getClosedLoopController();

    private final RelativeEncoder footEncoder = FootMotor.getEncoder(); // built-in NEO encoder

    static final DigitalInput SwitchFeet = new DigitalInput(4);

    double wantedSpeed = 0.0;

  /** Creates a new Feeder. */
 /* public Foot() {
    SparkMaxConfig config = new SparkMaxConfig();

    config
      .inverted(true)
      .smartCurrentLimit(40, 40);
      
      config.closedLoop
      .p(0.002)
      .i(0)
      .d(0);

      FootMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  public void moveFoot(double wantedSpeed) {
    this.wantedSpeed = wantedSpeed;
    if(!footSwitchClicked()) {
      FOOTER_CONTROLLER.setSetpoint(wantedSpeed, ControlType.kDutyCycle);   

    }
    
    else {
      wantedSpeed = 0.0;
    }
      // failsafe ^^
  }

  public double getFootPosition() {
    return footEncoder.getPosition();
  }

  public double getCurrent() {
    return FootMotor.getOutputCurrent();
  }




  public boolean footSwitchClicked() { return !SwitchFeet.get(); }
  
  @Override
  public void periodic() {
        SmartDashboard.putNumber("Foot Position", getFootPosition());
        SmartDashboard.putNumber("Wanted Foot Position", wantedSpeed);

    // This method will be called once per scheduler run
  }
}
*/