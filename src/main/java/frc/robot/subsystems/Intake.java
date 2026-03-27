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

public class Intake extends SubsystemBase {

   private final static SparkMax IntakeMotor = new SparkMax(Constants.Motors.INTAKE_MOTOR_ID_1, MotorType.kBrushless);

  private static final SparkClosedLoopController INTAKE_CONTROLLER = IntakeMotor.getClosedLoopController();

    private final RelativeEncoder IntakeEncoder = IntakeMotor.getEncoder(); // built-in NEO encoder
  /** Creates a new Intake. */
  public Intake() {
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

  public void setIntakeSpeed(double speedInRPM) {
    INTAKE_CONTROLLER.setSetpoint(speedInRPM, ControlType.kDutyCycle);    

    Constants.Intake.intakeActive = speedInRPM != 0;
  }

  public double getIntakeVelocity() {
    return IntakeEncoder.getVelocity();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Intake Velocity", getIntakeVelocity());

    SmartDashboard.putBoolean("Intake Active", Constants.Intake.intakeActive);


    // This method will be called once per scheduler run
  }
}
