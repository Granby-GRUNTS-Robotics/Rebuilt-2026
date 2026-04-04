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

public class Carousel extends SubsystemBase {

  private final static SparkMax CarouselMotor = new SparkMax(Constants.Motors.CAROUSEL_MOTOR_ID_1, MotorType.kBrushless);

  private static final SparkClosedLoopController CAROUSEL_CONTROLLER = CarouselMotor.getClosedLoopController();

  private final RelativeEncoder CarouselEncoder = CarouselMotor.getEncoder(); // built-in NEO encoder
  
  
  /** Creates a new Carousel. */
  public Carousel() {
    SparkMaxConfig config = new SparkMaxConfig();

    config
      .inverted(false)
      .smartCurrentLimit(40, 40);
      
      config.closedLoop
      .p(0.002)
      .i(0)
      .d(0);
      
      CarouselMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  public void setCarouselSpeed(double percentOut) {
    CAROUSEL_CONTROLLER.setSetpoint(percentOut, ControlType.kDutyCycle); 

    Constants.Carousel.carouselActive = percentOut != 0;
  }

  public double getCarouselVelocity() {
    return CarouselEncoder.getVelocity();
  }



  @Override
  public void periodic() {
    SmartDashboard.putNumber("Carousel Velocity", getCarouselVelocity());
    
   // SmartDashboard.putBoolean("Carousel Active", Constants.Carousel.carouselActive);

    //Mr Collen's start changes to show PID on smartdashboard.  This should be commented out when not testing PID..I think that is best
    //Constants.Carousel.carouselSpeed = SmartDashboard.getNumber("Carousel Speed", 0.65);


    // This method will be called once per scheduler run
  }
}
