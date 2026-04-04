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

    private final RelativeEncoder leadEncoder = LeadShooterMotor.getEncoder(); // built-in NEO encoder

    private final double defaultP = 0.0008;
    private final double defaultI = 0.0;
    private final double defaultD = 0.0;

    private final double defaultFf = 0.0;

  public Shooter() {
    SparkMaxConfig config = new SparkMaxConfig();
    SparkMaxConfig config2 = new SparkMaxConfig();

      config
      .idleMode(IdleMode.kCoast)
      .inverted(false);

      config.closedLoop
     /*  .p(defaultP)
      .i(defaultI)
      .d(defaultD); */
      .pidf(defaultP, defaultI, defaultD, defaultFf);
  

      config2
      .follow(LeadShooterMotor);
/* Mr Collen commented this out.  Should get from lead motor
      //.idleMode(IdleMode.kCoast) 
     // .inverted(false)

        Mr Collen: I don't think we need to set PID for follwer.  It should get it from lead motor config
      config2.closedLoop
      .p(0.0008)
      .i(0)
      .d(0);
      */

      /*  //  MAXMotion parameters (unused) //Mr Collen": We can try this to see if better
    config.closedLoop.maxMotion
    .cruiseVelocity(2200)
    .maxAcceleration(1800)
    .allowedProfileError(3.0);
    */

    LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    FollowShooterMotor.configure(config2, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

  }

  public void setShooterSpeed(double speedInRPM) {
    LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    //LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kMAXMotionVelocityControl);

    
  }

  public void setShooterDuty(double percentOut) {
    //LEAD_SHOOT_CONTROLLER.setSetpoint(speedInRPM, ControlType.kVelocity);
    LEAD_SHOOT_CONTROLLER.setSetpoint(percentOut, ControlType.kDutyCycle);

    Constants.Shooter.shooterActive = percentOut != 0;
    
  }

  public double getShooterVelocity() {
    return leadEncoder.getVelocity();
  }

/*   public double getEncoderPro() {

    return LeadShooterMotor.
  }
*/



  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Lead Shooter Velocity", getShooterVelocity());
    SmartDashboard.putBoolean("Shooter Active", Constants.Shooter.shooterActive);
    
    double kP = 0.0;
    double kI = 0.0; 
    double kD = 0.0;
    double kFf = 0.0;

    SmartDashboard.putNumber("kP_Actual", defaultP);
    SmartDashboard.putNumber("kP_Desired", kP);
    
    SmartDashboard.putNumber("kI_Actual", defaultD);
    SmartDashboard.putNumber("kI_Desired", kI);
   
    SmartDashboard.putNumber("kD_Actual", defaultD);
    SmartDashboard.putNumber("kD_Desired", kD);


    SmartDashboard.putNumber("kF_Actual", defaultFf);
    SmartDashboard.putNumber("kF_Desired", kFf);

    //Mr Collen's start changes to show PID on smartdashboard.  This should be commented out when not testing PID..I think that is best
     kP = SmartDashboard.getNumber("kP", defaultP);
     kI = SmartDashboard.getNumber("kI", defaultI);
     kD = SmartDashboard.getNumber("kD", defaultD);


    SparkMaxConfig config = new SparkMaxConfig();

    config.closedLoop
      .p(kP)
      .i(kI)
      .d(kD);

      LeadShooterMotor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

     //Mr Collen's End changes to show PID on smartdashboard

  }
}
