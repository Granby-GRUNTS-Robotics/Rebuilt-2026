// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.IntakeIO;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;

public class IntakeIOReal implements IntakeIO {

   private static final SparkMax IntakeMotor = new SparkMax(Constants.Motors.INTAKE_MOTOR_ID_1, MotorType.kBrushless);


    private final RelativeEncoder IntakeEncoder = IntakeMotor.getEncoder(); // built-in NEO encoder
  /** Creates a new Intake. */
  public IntakeIOReal() {
    SparkMaxConfig config = new SparkMaxConfig();

    config
      .inverted(true)
      .smartCurrentLimit(40, 40);
      
      config.closedLoop
      .p(0.002)
      .i(0)
      .d(0);

      IntakeMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  public double getIntakeVelocity() {
    return IntakeEncoder.getVelocity();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake Velocity", getIntakeVelocity());

  }



  @Override
  public void setIntakeDuty(double percentOut) {
    IntakeMotor.set(percentOut);
  }

  @Override
  public void setRunning(boolean runIntake) {
    setIntakeDuty(runIntake ? Constants.Intake.speedFull : 0.0);
  }

  @Override
  public boolean isFuelInsideIntake() {
    return false; // real robot should use beam break later
  }

  @Override
  public boolean transferFuelToShooter() {
    return true;
  }

  @Override
  public void preloadFuel(int amount) {
  }
  
}
