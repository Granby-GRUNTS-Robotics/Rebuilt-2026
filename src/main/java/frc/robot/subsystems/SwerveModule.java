// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.controls.PositionDutyCycle;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.Constants;

public class SwerveModule {
    private final SparkMax driveMotor;
    private final TalonFX turnMotor;

    private final RelativeEncoder driveEncoder;
    private final CANcoder cancoder;

    private final double absoluteEncoderOffsetRotations; // MUST be rotations (0..1)

    public SwerveModule(
            int driveMotorId,
            int turningMotorId,
            boolean driveMotorReversed,
            boolean turningMotorReversed,
            int absoluteEncoderId,
            double absoluteEncoderOffsetRotations,
            boolean absoluteEncoderReversed) {

        this.absoluteEncoderOffsetRotations = absoluteEncoderOffsetRotations;

        // --- CANcoder (absolute) ---
        cancoder = new CANcoder(absoluteEncoderId);

        CANcoderConfiguration ccCfg = new CANcoderConfiguration();
        ccCfg.MagnetSensor.MagnetOffset = this.absoluteEncoderOffsetRotations; // rotations (0..1), can be negative too
        ccCfg.MagnetSensor.SensorDirection = absoluteEncoderReversed
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        cancoder.getConfigurator().apply(ccCfg);

        // --- Drive SparkMax ---
        driveMotor = new SparkMax(driveMotorId, MotorType.kBrushless);
        SparkMaxConfig driveCfg = new SparkMaxConfig();

        double wheelCircumference = Math.PI * Constants.WHEEL_DIAMETER;
        double wheelRotationsPerMotorRotation = 1.0 / Constants.SPEED_GEAR_RATIO;

        driveCfg.inverted(driveMotorReversed).idleMode(IdleMode.kBrake);

        driveCfg.encoder
                .positionConversionFactor(wheelCircumference * wheelRotationsPerMotorRotation)
                .velocityConversionFactor((wheelCircumference * wheelRotationsPerMotorRotation) / 60.0);

        driveMotor.configure(driveCfg, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        driveEncoder = driveMotor.getEncoder();

        // --- Turn TalonFX ---
        turnMotor = new TalonFX(turningMotorId);
        TalonFXConfiguration turnCfg = new TalonFXConfiguration();

        turnCfg.Slot0.kP = Constants.kP_STEERING;
        turnCfg.Slot0.kI = Constants.kI_STEERING;
        turnCfg.Slot0.kD = Constants.kD_STEERING;

        turnCfg.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        turnCfg.MotorOutput.Inverted = turningMotorReversed
                ? InvertedValue.CounterClockwise_Positive
                : InvertedValue.Clockwise_Positive;

        // We will use the TalonFX rotor position for closed-loop,
        // but sync it to absolute at startup.
        turnMotor.getConfigurator().apply(turnCfg);

        // IMPORTANT: Sync turning motor position to absolute encoder on boot
        syncSteeringToAbsolute();
        resetEncoders();
        stop();
    }

    // --- Drive ---
    public double getSpeedPosition() {
        return driveEncoder.getPosition(); // meters (because conversion factor)
    }

    public double getSpeedVelocity() {
        return driveEncoder.getVelocity(); // m/s (because conversion factor)
    }
    public double getMotorPosition() {
        return (turnMotor.getPosition().getValueAsDouble()) / Constants.DIRECTION_GEAR_RATIO;
    }
    // --- Turn ---
    public double getDirectionPosition() {
        // radians of module angle
        double motorRot = turnMotor.getPosition().getValueAsDouble(); // motor rotations
        double moduleRot = motorRot / Constants.DIRECTION_GEAR_RATIO; // module rotations
        return moduleRot * 2.0 * Math.PI;
    }

    public Rotation2d getAbsoluteEncoderRotation() {
        // module rotation (0..1) -> Rotation2d
        return Rotation2d.fromRotations(cancoder.getAbsolutePosition().getValueAsDouble());
    }

    public double getAbsoluteEncoderAngle() {
        return cancoder.getAbsolutePosition().getValueAsDouble(); // rotations (0..1)
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(
                getSpeedPosition(),
                Rotation2d.fromRadians(getDirectionPosition()));
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(
                getSpeedVelocity(),
                Rotation2d.fromRadians(getDirectionPosition()));
    }

    public void resetEncoders() {
        driveEncoder.setPosition(0);
        // do NOT zero the turning motor here; it is synced to absolute
    }

    /**
     * Call this once on boot (or whenever you want to re-zero steering).
     * Sets the TalonFX rotor position such that "current rotor position" matches the absolute wheel angle.
     */
    public void syncSteeringToAbsolute() {
        double absModuleRot = cancoder.getAbsolutePosition().getValueAsDouble(); // 0..1 module rotations
        double motorRot = absModuleRot * Constants.DIRECTION_GEAR_RATIO;         // motor rotations
        turnMotor.setPosition(motorRot);
    }

    public void setDesiredState(SwerveModuleState desiredState) {
        Rotation2d currentAngle = getState().angle;
    
        if (Math.abs(desiredState.speedMetersPerSecond) < 0.05) {
            desiredState = new SwerveModuleState(0, currentAngle);
        } else {
            desiredState = SwerveModuleState.optimize(desiredState, currentAngle);
        }
    
        double speedPercent = desiredState.speedMetersPerSecond / Constants.MAX_SPEED_MPS;
        driveMotor.set(speedPercent);
    
        double currentMotorRot = turnMotor.getPosition().getValueAsDouble();
        double currentModuleRot = currentMotorRot / Constants.DIRECTION_GEAR_RATIO;
    
        double desiredModuleRot = desiredState.angle.getRotations();
    
        double error = desiredModuleRot - currentModuleRot;
        error -= Math.round(error);
    
        double targetModuleRot = currentModuleRot + error;
        double targetMotorRot = targetModuleRot * Constants.DIRECTION_GEAR_RATIO;
    
        turnMotor.setControl(new PositionDutyCycle(targetMotorRot));
    }



    public void stop() {
        driveMotor.set(0);
        // leave turn motor holding position (brake)
    }
}
