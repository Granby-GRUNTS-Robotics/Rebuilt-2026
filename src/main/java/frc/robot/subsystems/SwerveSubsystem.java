// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft = new SwerveModule(
        Constants.Motors.LEFT_FRONT_SPEED,
        Constants.Motors.LEFT_FRONT_DIRECTION,
        Constants.LEFT_FRONT_SPEED_REVERSED,
        Constants.LEFT_FRONT_DIRECTION_REVERSED,
        Constants.Encoders.LEFT_FRONT,
        Constants.LEFT_FRONT_OFFSET,
        Constants.LEFT_FRONT_CANCODER_REVERSED
    );

    private final SwerveModule frontRight = new SwerveModule(
        Constants.Motors.RIGHT_FRONT_SPEED,
        Constants.Motors.RIGHT_FRONT_DIRECTION,
        Constants.RIGHT_FRONT_SPEED_REVERSED,
        Constants.RIGHT_FRONT_DIRECTION_REVERSED,
        Constants.Encoders.RIGHT_FRONT,
        Constants.RIGHT_FRONT_OFFSET,
        Constants.RIGHT_FRONT_CANCODER_REVERSED
    );

    private final SwerveModule backLeft = new SwerveModule(
        Constants.Motors.LEFT_BACK_SPEED,
        Constants.Motors.LEFT_BACK_DIRECTION,
        Constants.LEFT_BACK_SPEED_REVERSED,
        Constants.LEFT_BACK_DIRECTION_REVERSED,
        Constants.Encoders.LEFT_BACK,
        Constants.LEFT_BACK_OFFSET,
        Constants.LEFT_BACK_CANCODER_REVERSED
    );

    private final SwerveModule backRight = new SwerveModule(
        Constants.Motors.RIGHT_BACK_SPEED,
        Constants.Motors.RIGHT_BACK_DIRECTION,
        Constants.RIGHT_BACK_SPEED_REVERSED,
        Constants.RIGHT_BACK_DIRECTION_REVERSED,
        Constants.Encoders.RIGHT_BACK,
        Constants.RIGHT_BACK_OFFSET,
        Constants.RIGHT_BACK_CANCODER_REVERSED
    );

    private final Pigeon2 gyro = new Pigeon2(Constants.PIGEON_ID);
    private final SwerveDriveKinematics kinematics;
    public RobotConfig config;

    // Standard deviations for pose estimation
    private static final edu.wpi.first.math.Vector<N3> stateStdDevs = VecBuilder.fill(0.05, 0.05,
            Units.degreesToRadians(5));
    private static final edu.wpi.first.math.Vector<N3> visionMeasurementStdDevs = VecBuilder.fill(0.5, 0.5,
            Units.degreesToRadians(5));

    public final SwerveDrivePoseEstimator poseEstimator;
    private final Field2d field2d = new Field2d();

    public boolean isRedAlliance = false;

    public SwerveSubsystem() {
        // Restart robot encoders on startup
        resetAllEncoders();
        zeroGyro();

        // Initialize kinematics
        kinematics = new SwerveDriveKinematics(
            new Translation2d(Constants.WHEEL_BASE / 2, Constants.TRACK_WIDTH / 2),     // Front Left
            new Translation2d(Constants.WHEEL_BASE / 2, -Constants.TRACK_WIDTH / 2),    // Front Right
            new Translation2d(-Constants.WHEEL_BASE / 2, Constants.TRACK_WIDTH / 2),    // Back Left
            new Translation2d(-Constants.WHEEL_BASE / 2, -Constants.TRACK_WIDTH / 2)    // Back Right
        );

        // Configure vision (if using Limelight)
        if (Constants.Vision.limelightName3g != null) {
            NetworkTableInstance.getDefault().getTable(Constants.Vision.limelightName3g).getEntry("pipeline").setInteger(0);
        }

        // Initialize pose estimator
        poseEstimator = new SwerveDrivePoseEstimator(
            kinematics,
            getRotation2d(),
            getModulePosition(),
            new Pose2d(),
            stateStdDevs,
            visionMeasurementStdDevs
        );

        // Setup Shuffleboard
        ShuffleboardTab tab = Shuffleboard.getTab("Swerve");
        tab.addString("Pose", this::getFormattedPose).withPosition(0, 0).withSize(2, 0);
        tab.add("Field", field2d).withPosition(2, 0).withSize(6, 4);

        // Configure PathPlanner AutoBuilder
        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            System.err.println("Failed to load PathPlanner config: " + e.getMessage());
        }

        // Configure AutoBuilder
        AutoBuilder.configure(
            this::getCurrentPose,
            this::resetPose,
            this::getSpeeds,
            this::driveRobotRelative,
            new PPHolonomicDriveController(
                new PIDConstants(5, 0, 0),
                new PIDConstants(3, 0, 0)
            ),
            config,
            () -> {
                var alliance = DriverStation.getAlliance();
                if (alliance.isPresent()) {
                    return alliance.get() == DriverStation.Alliance.Red;
                }
                return false;
            },
            this
        );

        // Set alliance
        var alliance = DriverStation.getAlliance();
        if (alliance.isPresent()) {
            isRedAlliance = (alliance.get() == DriverStation.Alliance.Red);
        }
    }

    // Return position of the swerve modules for odometry
    public SwerveModulePosition[] getModulePosition() {
        return new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
        };
    }

    // Return state of the swerve modules for odometry
    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
            frontLeft.getState(),
            frontRight.getState(),
            backLeft.getState(),
            backRight.getState()
        };
    }


    public void snapSwervesToZero() {
        setModuleStates(new SwerveModuleState[] {
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
            new SwerveModuleState(0.0, Rotation2d.fromDegrees(0))
        });
    }

    public double getHeading() {
        return Math.IEEEremainder(gyro.getYaw().getValueAsDouble(), 360);
    }

    public Rotation2d getHeadingRot2d() {
        return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
    }

    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    public void resetAllEncoders() {
        frontLeft.resetEncoders();
        frontRight.resetEncoders();
        backLeft.resetEncoders();
        backRight.resetEncoders();
    }

    public double getRoll() {
        return gyro.getRoll().getValueAsDouble();
    }

    public double getPitch() {
        return gyro.getPitch().getValueAsDouble();
    }

    public void zeroGyro() {
        gyro.setYaw(0);
    }

    @Override
    public void periodic() {
        // Update SmartDashboard with module information
        SmartDashboard.putNumber("Robot Heading", getHeading());
        SmartDashboard.putNumber("Robot Roll", getRoll());
        SmartDashboard.putNumber("Robot Pitch", getPitch());

        SmartDashboard.putNumber("FL CANcoder Raw", frontLeft.getAbsoluteEncoderAngle());
        SmartDashboard.putNumber("FR CANcoder Raw", frontRight.getAbsoluteEncoderAngle());
        SmartDashboard.putNumber("BL CANcoder Raw", backLeft.getAbsoluteEncoderAngle());
        SmartDashboard.putNumber("BR CANcoder Raw", backRight.getAbsoluteEncoderAngle());
    
        SmartDashboard.putNumber("FL Angle (rad)", frontLeft.getDirectionPosition());
        SmartDashboard.putNumber("FR Angle (rad)", frontRight.getDirectionPosition());
        SmartDashboard.putNumber("BL Angle (rad)", backLeft.getDirectionPosition());
        SmartDashboard.putNumber("BR Angle (rad)", backRight.getDirectionPosition());
        
        SmartDashboard.putNumber("FL Motor Position", frontLeft.getMotorPosition() );
        SmartDashboard.putNumber("FR Motor Position", frontRight.getMotorPosition() );
        SmartDashboard.putNumber("BL Motor Position", backLeft.getMotorPosition() );
        SmartDashboard.putNumber("BR Motor Position", backRight.getMotorPosition() );

        SmartDashboard.putBoolean("Slow Mode Enabled", isSlowMode());

        // Update pose estimator with wheel odometry
        poseEstimator.update(getRotation2d(), getModulePosition());

        // Update field visualization
        field2d.setRobotPose(getCurrentPose());
    }

    public void stopModules() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, Constants.MAX_SPEED_MPS);
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }

    public ChassisSpeeds getSpeeds() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveRobotRelative(ChassisSpeeds robotRelativeSpeeds) {
        ChassisSpeeds targetSpeeds = ChassisSpeeds.discretize(robotRelativeSpeeds, 0.02);
        SwerveModuleState[] targetStates = kinematics.toSwerveModuleStates(targetSpeeds);
        setModuleStates(targetStates);
    }
    // dig in
    public void shootingDirectionLock() {
        setModuleStates(new SwerveModuleState[] {
            new SwerveModuleState(0.01, Rotation2d.fromDegrees(45)), // front left swerve wheel
            new SwerveModuleState(0.01, Rotation2d.fromDegrees(-45)), // front right swerve wheel
            new SwerveModuleState(0.01, Rotation2d.fromDegrees(-45)), // back left swerve wheel
            new SwerveModuleState(0.01, Rotation2d.fromDegrees(45)) // back right swerve wheel

        });
        System.out.println("!!!!!!!!!!! - - - DIRECTION LOCK METHOD REACHED - - - !!!!!!!!!!!");

    }



    private String getFormattedPose() {
        var pose = getCurrentPose();
        return String.format("(%.2f, %.2f) %.2f°", 
            pose.getX(), 
            pose.getY(),
            pose.getRotation().getDegrees());
    }

    public Pose2d getCurrentPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d pose) {
        poseEstimator.resetPosition(getRotation2d(), getModulePosition(), pose);
    }

    public void toggleSlowMode() {
        Constants.isSlow = !Constants.isSlow;
    }

    public void toggleFieldCentric() {
        Constants.isFieldCentric = !Constants.isFieldCentric;
    }

    public boolean isSlowMode() {
        return Constants.isSlow;
    }

    public boolean isFieldCentric() {
        return Constants.isFieldCentric;
    }

    public double getZSpeed() {
    return Units.degreesToRadians(gyro.getAngularVelocityZWorld().getValueAsDouble());
}

    // Helper method to drive the robot (for teleop)
    public void drive(double xSpeed, double ySpeed, double rotSpeed, boolean isFieldCentric) {
        ChassisSpeeds chassisSpeeds;
        
        if (isFieldCentric) {
            chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                xSpeed * Constants.TELEOP_MAX_SPEED_MPS,
                ySpeed * Constants.TELEOP_MAX_SPEED_MPS,
                rotSpeed * Constants.TELEOP_MAX_ANGULAR_SPEED_PER_SEC,
                getRotation2d()
            );
        } else {
            chassisSpeeds = new ChassisSpeeds(
                xSpeed * Constants.TELEOP_MAX_SPEED_MPS,
                ySpeed * Constants.TELEOP_MAX_SPEED_MPS,
                rotSpeed * Constants.TELEOP_MAX_ANGULAR_SPEED_PER_SEC
            );
        }

        driveRobotRelative(chassisSpeeds);
    }
}