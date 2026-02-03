// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

///import com.ctre.phoenix.sensors.CANCoder;  // Mr Collen Not used in 2025 and not found in 2026 so I removed
///import com.ctre.phoenix.sensors.CANCoderConfiguration; // Mr Collen Not used in 2025 and not found in 2026 so I removed
//import com.ctre.phoenix.sensors.SensorTimeBase;  // Mr Collen Not used in 2025 and not found in 2026 so I removed
///import com.revrobotics.AbsoluteEncoder;  // Mr Collen Not used in 2025 and not found in 2026 so I removed
import com.revrobotics.spark.SparkMax;
//import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.FeedbackSensor;  // Mr Collen:  added this since line above not valide for 2026
import com.revrobotics.spark.config.ClosedLoopConfig;

import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;

/** Add your docs here. ****/

public class SwerveModule {

  private final SparkMax speedMotor;
  private final TalonFX directionMotor;
  

  private final RelativeEncoder speedEncoder;
  private final CANcoder directionEncoder;

  private final PIDController turningPidController;
    
  

  private final CANcoder cancoderDirectionEncoder;  // CANCoder is an absolute encoder
  final CANcoderConfiguration m_cancoderConfig = new CANcoderConfiguration();


  private final boolean encoderReversed;
  private final double encoderOffsetRad;

  private final Rotation2d absoluteEncoderOffset;

  public SwerveModule(int driveMotorId, int turningMotorId, boolean driveMotorReversed, boolean turningMotorReversed, 
                      int absoluteEncoderId, Rotation2d absoluteEncoderOffset, boolean absoluteEncoderReversed)
  {
    this.absoluteEncoderOffset = absoluteEncoderOffset;
    
    encoderOffsetRad = absoluteEncoderOffset.getRadians();
    encoderReversed = absoluteEncoderReversed;
    cancoderDirectionEncoder = new CANcoder(absoluteEncoderId);


    speedMotor = new SparkMax(driveMotorId, MotorType.kBrushless);
    SparkMaxConfig speedMotorConfig = new SparkMaxConfig();
    
    directionMotor = new TalonFX(turningMotorId);
    TalonFXConfiguration directionMotorConfig = new TalonFXConfiguration();

speedMotorConfig
    .inverted(driveMotorReversed)
    .idleMode(IdleMode.kBrake);
speedMotorConfig.encoder
    .positionConversionFactor(Constants.speedEncoderRotationToMeter)
    .velocityConversionFactor(Constants.speedEncoderRPMToMPS);
speedMotorConfig.closedLoop
    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
    .pid(1.0, 0.0, 0.0);
    
    speedMotor.configure(speedMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);


          directionMotorConfig.Slot0.kP = 1.0;

          directionMotor.getConfigurator().apply(directionMotorConfig);
          directionMotor.setNeutralMode(NeutralModeValue.Brake);

/*   directionMotorConfig
    .inverted(turningMotorReversed)
    .idleMode(IdleMode.kBrake);
  directionMotorConfig.encoder
    .positionConversionFactor(Constants.directionEncoderRotationToRadian)
    .velocityConversionFactor(Constants.directionEncoderRPMToRadsPS);
  directionMotorConfig.closedLoop
    .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
    .pid(Constants.kPTurning, 0, 0);
    
    directionMotor.configure(directionMotorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
*/

    /*speedEncoder = speedMotor.getEncoder();
    directionEncoder = directionMotor.getEncoder();

    // Change neo drive motor encoder conversion factors
    speedEncoder.setPositionConversionFactor(Constants.speedEncoderRotationToMeter);
    speedEncoder.setVelocityConversionFactor(Constants.speedEncoderRPMToMPS);

    // Change conversion factors for neo turning encoders - Should be radians
    directionEncoder.setPositionConversionFactor(Constants.directionEncoderRotationToRadian);
    directionEncoder.setVelocityConversionFactor(Constants.directionEncoderRPMToRadsPS);*/
    speedEncoder = speedMotor.getEncoder();
    //directionEncoder = directionMotor.getEncoder();
    directionEncoder = new CANcoder(absoluteEncoderId);

    turningPidController = new PIDController(Constants.kPTurning, 0, 0);
    //turningPidController = new PIDController(Constants.kPTurning, 0, 0);
    turningPidController.enableContinuousInput(-Math.PI, Math.PI);

    resetEncoders();
    //resetToAbsolute();  //Todd

    stop(); //Todd - seeing if this sets wheels straight at start up 8-22-23
  }

  public Rotation2d getAngle() {
    double rotations = cancoderDirectionEncoder.getAbsolutePosition().getValueAsDouble();

    return Rotation2d.fromRotations(rotations).minus(absoluteEncoderOffset);
  }

  public double getSpeedPosition()
  {
    return speedEncoder.getPosition();
  }

  public double getDirectionPosition()
  {
    return directionEncoder.getPosition().getValueAsDouble();//cancoderDirectionEncoder.getAbsolutePosition(); //directionEncoder.getPosition();
  }

  public double getSpeedVelocity()
  {
    return speedEncoder.getVelocity();
  }

  public double getDirectionVelocity()
  {
    return directionEncoder.getVelocity().getValueAsDouble();
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
      //speedEncoder.getPosition(), getAngle());
      //speedEncoder.getPosition(), new Rotation2d(getDirectionPosition()));
      getSpeedPosition(), new Rotation2d(getDirectionPosition()));
  }

  public double getAbsoluteEncoderRad()
  {
    //double angle = cancoderDirectionEncoder.getAbsolutePosition(); 
    double angle = cancoderDirectionEncoder.getAbsolutePosition().getValueAsDouble(); 
    //angle +=  .01;
    //System.out.printf("from getAbsoluteEncoderRad to see if angle is degrees or roations*******: %.2f%n", angle);
    //double angle = cancoderDirectionEncoder.getBusVoltage()/ RobotController.getVoltage5V(); 
    //////Scott's change from This line to one below this line:       angle = Math.toRadians(angle);
    angle = angle * 2 * Math.PI;
    angle -= encoderOffsetRad;
    return angle * (encoderReversed ? -1.0 : 1.0);
  }

  public void resetEncoders()
  {
    speedEncoder.setPosition(0);
    directionEncoder.setPosition(getAbsoluteEncoderRad());
    //directionEncoder.setPosition(getAbsoluteEncoderRad() - encoderOffsetRad);  //Todd: To reset I think we need the offset not just current position
    //directionEncoder.setPosition(cancoderDirectionEncoder.getAbsolutePosition() - endocderJustAngleOffset);  //Todd: To reset I think we need the offset not just current position
  }

  public SwerveModuleState getState()
  {
    return new SwerveModuleState(getSpeedVelocity(), new Rotation2d(getDirectionPosition()));
    //return new SwerveModuleState(getSpeedVelocity(), getAngle());   //Todd
  }

  public void setDesiredState(SwerveModuleState state)
  {
    SmartDashboard.putNumber("speed", state.speedMetersPerSecond);
    if (Math.abs(state.speedMetersPerSecond) < 0.001)
    {
    //   stop();
    //   return;
    }

    state = SwerveModuleState.optimize(state, getState().angle);

    // Scale motor down using robot max speed in Meters per second
    speedMotor.set(state.speedMetersPerSecond / Constants.physicalMaxSpeedMPS);

    directionMotor.set(turningPidController.calculate(getDirectionPosition(), state.angle.getRadians()));
    SmartDashboard.putString("Swerve[" + (cancoderDirectionEncoder.getDeviceID() / 10 ) + "] state", state.toString());
  }

  // Todd
  public double getAbsoluteEncoderAngle()
  {
     double angleOnly = cancoderDirectionEncoder.getAbsolutePosition().getValueAsDouble();
     return angleOnly;
  }
 
  public void stop()
  {
    speedMotor.set(0);
    directionMotor.set(0);
  }
}