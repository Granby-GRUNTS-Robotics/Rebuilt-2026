// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {
    // Controller
    public static final int kDriverControllerPort = 0;
    public static final int PIGEON_ID = 1;

    // Motor IDs
    public static class Motors {
        // Drive Motors
        public static final int LEFT_FRONT_SPEED = 20;
        public static final int LEFT_FRONT_DIRECTION = 21;
        public static final int RIGHT_FRONT_SPEED = 10;
        public static final int RIGHT_FRONT_DIRECTION = 11;
        public static final int LEFT_BACK_SPEED = 30;
        public static final int LEFT_BACK_DIRECTION = 31;
        public static final int RIGHT_BACK_SPEED = 40;
        public static final int RIGHT_BACK_DIRECTION = 41;

        // Intake Motors
        public static final int INTAKE_MOTOR_ID_1 = 54; // lead motor

        // Carousel Motors
        public static final int CAROUSEL_MOTOR_ID_1 = 55; // lead motor

        // Feeder Motors
        public static final int FEEDER_MOTOR = 56; // lead motor

        // Shooter Motors
        public static final int SHOOTER_MOTOR_ID_1 = 60; // lead motor
        public static final int SHOOTER_MOTOR_ID_2 = 61;

        // Climb Motors
        public static final int TILT_MOTOR_ID = 50;

        public static final int CLIMB_MOTOR_ID_1 = 51;
        public static final int CLIMB_MOTOR_ID_2 = 52;
        // public static final int FOOT_MOTOR = 53;

    }

    // CANcoder IDs
    public static class Encoders {
        public static final int LEFT_FRONT = 22;
        public static final int RIGHT_FRONT = 12;
        public static final int LEFT_BACK = 42;
        public static final int RIGHT_BACK = 32;
    }

    public static class SimulationConstants {
        public static final double DT = 0.02;
        /*
         * MAX_ACCEL_MPS2 = 4.0
         * sluggish/slow
         * MAX_ACCEL_MPS2 = 8.0
         * snappier
         */

        public static final double MAX_ACCEL_MPS2 = 1.5;
        /*
         * MAX_STEER_RATE_RAD_PER_SEC = 6.0–12.0
         */
        public static final double MAX_STEER_RATE_RAD_PER_SEC = 2 * Math.PI;

        public static final double FRICTION_DECAY = 0.8;
        /*
         * // light:
         * ROBOT_MASS_KG = 45.0;
         * / ~100.2 lbs \
         * 
         * // average:
         * ROBOT_MASS_KG = 55.0;
         * / ~121.3 lbs \
         * 
         * // heavy:
         * ROBOT_MASS_KG = 65.0;
         * / ~143.3 lbs \
         */

        public static final double ROBOT_MASS_KG = 65.0;
        public static final double BASE_SIM_MASS_KG = 60.0;

    
        public static final double[][] fuelPoseArray = {
            { 7.415, 6.271, 0.0 }, // Fuel 1
            { 7.569, 6.271, 0.0 }, // Fuel 2
            { 7.723, 6.271, 0.0 }, // Fuel 3
            { 7.877, 6.271, 0.0 }, // Fuel 4
            { 8.031, 6.271, 0.0 }, // Fuel 5    
            { 8.185, 6.271, 0.0 }, // Fuel 6
            { 8.339, 6.271, 0.0 }, // Fuel 7
            { 8.493, 6.271, 0.0 }, // Fuel 8
            { 8.647, 6.271, 0.0 }, // Fuel 9
            { 8.801, 6.271, 0.0 }, // Fuel 10
            { 8.955, 6.271, 0.0 }, // Fuel 11
            { 9.109, 6.271, 0.0 }, // Fuel 12
        }; //   ^ called 30x ^  \\


        // shooting constants for sim
        // measured in velocity (m/ps)
        public static final double simHubShot = 7.0;
        public static final double simRampShot = 7.0;
        public static final double simLadderShot = 8.0;
        public static final double simTrenchShot = 9.0;
    }


    public static final double LEFT_FRONT_OFFSET = 0.037109375; // 0.0380859375;//-0.3464; //-0.346435546875; //
                                                                // Negative of raw reading
    public static final double RIGHT_FRONT_OFFSET = -0.05810546875; // -0.0546875; //-0.4599; //0.408203125; // Negative
                                                                    // of raw reading
    public static final double LEFT_BACK_OFFSET = -0.283447265625; // -0.283935546875; //0.4610; //0.086181640625; //
                                                                   // Negative of raw reading
    public static final double RIGHT_BACK_OFFSET = 0.29736328125; // 0.296630859375; //-0.0661; //-0.46875; // Negative
                                                                  // of raw reading

    // Motor Inversions (set true/false based on actual hardware)
    public static final boolean LEFT_FRONT_SPEED_REVERSED = true;
    public static final boolean RIGHT_FRONT_SPEED_REVERSED = false;
    public static final boolean LEFT_BACK_SPEED_REVERSED = true;
    public static final boolean RIGHT_BACK_SPEED_REVERSED = false;

    public static final boolean LEFT_FRONT_DIRECTION_REVERSED = true;
    public static final boolean RIGHT_FRONT_DIRECTION_REVERSED = true;
    public static final boolean LEFT_BACK_DIRECTION_REVERSED = true;
    public static final boolean RIGHT_BACK_DIRECTION_REVERSED = true;

    public static final boolean LEFT_FRONT_CANCODER_REVERSED = false;
    public static final boolean RIGHT_FRONT_CANCODER_REVERSED = false;
    public static final boolean LEFT_BACK_CANCODER_REVERSED = false;
    public static final boolean RIGHT_BACK_CANCODER_REVERSED = false;

    // Physical Dimensions
    public static final double WHEEL_DIAMETER = Units.inchesToMeters(3.86);
    public static final double TRACK_WIDTH = Units.inchesToMeters(21.875); // Left to right
    public static final double WHEEL_BASE = Units.inchesToMeters(22.375); // Front to back

    // Gear Ratios (motor rotations per wheel/steering rotation)
    public static final double SPEED_GEAR_RATIO = 6.75; // 6.75:1 reduction
    public static final double DIRECTION_GEAR_RATIO = (287.0 / 11.0); // 12.8:1 reduction (typical for steering)

    // Drive PID Constants (adjust through tuning)
    public static final double kP_DRIVE = 0.1;
    public static final double kI_DRIVE = 0.0;
    public static final double kD_DRIVE = 0.0;

    // Steering PID Constants (adjust through tuning)
    public static final double kP_STEERING = 0.5; // Start with 1.0, increase if too slow
    public static final double kI_STEERING = 0.0;
    public static final double kD_STEERING = 0.0;

    // Speed Limits
    public static final double MAX_SPEED_MPS = 4.6; // top speed (m/s)
    public static final double MAX_ANGULAR_SPEED_PER_SEC = Math.PI; // 2; // 2 full rotations per second

    // Teleop Speed Scaling
    public static final double TELEOP_MAX_SPEED_MPS = MAX_SPEED_MPS / 1.5;
    public static final double TELEOP_MAX_ANGULAR_SPEED_PER_SEC = MAX_ANGULAR_SPEED_PER_SEC / 1.5;

    // Robot States
    public static boolean isSlow = false;
    public static boolean isFieldCentric = true;

    // Kinematics
    public static final SwerveDriveKinematics DRIVE_KINEMATICS = new SwerveDriveKinematics(
            new Translation2d(WHEEL_BASE / 2, TRACK_WIDTH / 2), // Front Left
            new Translation2d(WHEEL_BASE / 2, -TRACK_WIDTH / 2), // Front Right
            new Translation2d(-WHEEL_BASE / 2, TRACK_WIDTH / 2), // Back Left
            new Translation2d(-WHEEL_BASE / 2, -TRACK_WIDTH / 2) // Back Right
    );

    // PathPlanner Configuration
    public static final PPHolonomicDriveController PATH_FOLLOWER_CONFIG = new PPHolonomicDriveController(
            new PIDConstants(5, 0, 0), // Translation PID
            new PIDConstants(3, 0, 0) // Rotation PID
    );

    // Limelight Configuration
    public static class Vision {
        public static final String limelightName3g = "limelight-threeg";
        public static final double HEIGHT_METERS = 0.473075; // 18.625 inches
        public static final double limelight3Degree = 16;

        // Camera offset from robot center
        public static final double X_OFFSET_METERS = 0.0254; // 1 inch forward
        public static final double Y_OFFSET_METERS = 0.1016; // 4 inches right

        // Pipeline IDs
        public static final int APRIL_TAG_PIPELINE = 0;
        public static final int RETRO_REFLECTIVE_PIPELINE = 1;
    }

    public static class Shooter {

        public static final double hubHeight = 162.0;

        public static boolean shooterActive = false;

        ////////////////////////////////////////////////////////
        // NOTE on shooting speeds:
        // Only one set of these can be turrned on at a time. Depending if using
        //////////////////////////////////////////////////////// kDutyCycle or kVelocity

        // Speeds using kDutyCycle (Range 1.0 to -1.0)
        public static final double reverseShooterSpeed = -0.30; // 0.0 m

        public static final double hubShot = 0.52; // 0.65 too far // 0.70 too far // 0.60 works /* 0.0 m */
        public static final double midShot = 0.62; // 1.7 m
        public static final double ladderShot = 0.90;
        public static final double trenchShot = 1.0; // 0.95; //1.0; // 2.1 m

    }

    public static class Intake {

        public static final double speedFull = -1;
        public static final double speedReverse = 0.75;

        public static final double speedSlow = -0.22; // keeps balls from going down intake when shooting

        public static boolean intakeActive = false;

    }

    public static class Carousel {
        // Mr Collen: Removed 'final' so carouselSpeed can be updated in periodic of
        // Carousel subsystem for testing
        // I don't think it will hurt to leave it like this BUT comment out testing in
        // periodic of Carousel subsystem
        // public static final double carouselSpeed = 0.65; // 0.30 good (slower?)
        // //0.60 good
        public static final double carouselSpeed = 0.65;
        public static final double carouselReverseSpeed = -0.30;

        public static boolean carouselActive = false;

    }

    public static class Feeder {
        public static double feederSpeed = 0.75; // 0.55;
        public static boolean feederActive;
        public static final double feederReverseSpeed = -0.30;

    }

    public static class Climber {
        public static final double HOME_POSITION = 0;
        public static final double HALF_UP_POSITION = 5;
        public static final double FULL_UP_POSITION = 24.60;
        public static final double FULL_DOWN_POSITION = -14.44; // orig. pos -22.88

        public static final double TILT_HOME = 0;
        public static final double MID_TILT = 29.86;
        public static final double FULL_TILT = 82.04139709472656;

    }
}