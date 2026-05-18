package frc.robot.subsystems;

import frc.robot.Constants;
import frc.robot.subsystems.SwerveModuleIO.SwerveModuleIOReal;
import frc.robot.subsystems.SwerveModuleIO.SwerveModuleIOSim;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;
import org.ironmaple.simulation.drivesims.COTS;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.drivesims.configs.DriveTrainSimulationConfig;
import org.ironmaple.simulation.drivesims.configs.SwerveModuleSimulationConfig;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.KilogramSquareMeters;
import static edu.wpi.first.units.Units.Kilograms;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Volts;

import java.util.ArrayList;


public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft;
    private final SwerveModule frontRight;
    private final SwerveModule backLeft;
    private final SwerveModule backRight;

    private final Pigeon2 gyro = new Pigeon2(Constants.PIGEON_ID);
    private final SwerveDriveKinematics kinematics;

    private static final edu.wpi.first.math.Vector<N3> stateStdDevs = VecBuilder.fill(0.05, 0.05,
            Units.degreesToRadians(5));

    private static final edu.wpi.first.math.Vector<N3> visionMeasurementStdDevs = VecBuilder.fill(0.5, 0.5,
            Units.degreesToRadians(5));

    public final SwerveDrivePoseEstimator poseEstimator;
    private final Field2d field2d = new Field2d();

    private SwerveDriveSimulation driveSimulation;

    public RobotConfig config;

    public boolean isRedAlliance = false;
    public boolean hasSpawnedFuel = false;

    private final ArrayList<Trajectory.State> robotTrajectoryHistory = new ArrayList<>();
    private double trajectoryTime = 0.0;
   
    private Pose2d pose = new Pose2d();

    private final StructPublisher<Pose3d> publisher = NetworkTableInstance.getDefault()
            .getStructTopic("RobotPose", Pose3d.struct)
            .publish();

    private final StructArrayPublisher<Pose3d> arrayPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("RobotPoseArray", Pose3d.struct)
            .publish();

    private final StructArrayPublisher<Pose3d> fuelPublisher = NetworkTableInstance.getDefault()
            .getStructArrayTopic("FuelPoses", Pose3d.struct)
            .publish();

    public SwerveSubsystem() {
        if (RobotBase.isSimulation()) {
            SwerveModuleSimulationConfig moduleConfig = new SwerveModuleSimulationConfig(
                    DCMotor.getNEO(1),
                    DCMotor.getKrakenX60(1),
                    Constants.SPEED_GEAR_RATIO,
                    Constants.DIRECTION_GEAR_RATIO,
                    Volts.of(0.2),
                    Volts.of(0.2),
                    Inches.of(3.86 / 2.0),
                    KilogramSquareMeters.of(0.03),
                    1.2);

            DriveTrainSimulationConfig driveTrainConfig = DriveTrainSimulationConfig.Default()
                    .withRobotMass(Kilograms.of(56.0))
                    .withGyro(COTS.ofPigeon2())
                    .withSwerveModule(() -> new SwerveModuleSimulation(moduleConfig))
                    .withTrackLengthTrackWidth(
                            Meters.of(Constants.WHEEL_BASE),
                            Meters.of(Constants.TRACK_WIDTH));

            driveSimulation = new SwerveDriveSimulation(driveTrainConfig, new Pose2d(3, 3, new Rotation2d()));

            SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);

            SimulatedArena.getInstance().clearGamePieces();

            spawnFuel();

            SwerveModuleSimulation[] modules = driveSimulation.getModules();

            frontLeft = new SwerveModule(new SwerveModuleIOSim(modules[0]));
            frontRight = new SwerveModule(new SwerveModuleIOSim(modules[1]));
            backLeft = new SwerveModule(new SwerveModuleIOSim(modules[2]));
            backRight = new SwerveModule(new SwerveModuleIOSim(modules[3]));

            System.out.println("MapleSim drivetrain registered");

        } else {
            frontLeft = new SwerveModule(
                    new SwerveModuleIOReal(
                            Constants.Motors.LEFT_FRONT_SPEED,
                            Constants.Motors.LEFT_FRONT_DIRECTION,
                            Constants.LEFT_FRONT_SPEED_REVERSED,
                            Constants.LEFT_FRONT_DIRECTION_REVERSED,
                            Constants.Encoders.LEFT_FRONT,
                            Constants.LEFT_FRONT_OFFSET,
                            Constants.LEFT_FRONT_CANCODER_REVERSED));

            frontRight = new SwerveModule(
                    new SwerveModuleIOReal(
                            Constants.Motors.RIGHT_FRONT_SPEED,
                            Constants.Motors.RIGHT_FRONT_DIRECTION,
                            Constants.RIGHT_FRONT_SPEED_REVERSED,
                            Constants.RIGHT_FRONT_DIRECTION_REVERSED,
                            Constants.Encoders.RIGHT_FRONT,
                            Constants.RIGHT_FRONT_OFFSET,
                            Constants.RIGHT_FRONT_CANCODER_REVERSED));

            backLeft = new SwerveModule(
                    new SwerveModuleIOReal(
                            Constants.Motors.LEFT_BACK_SPEED,
                            Constants.Motors.LEFT_BACK_DIRECTION,
                            Constants.LEFT_BACK_SPEED_REVERSED,
                            Constants.LEFT_BACK_DIRECTION_REVERSED,
                            Constants.Encoders.LEFT_BACK,
                            Constants.LEFT_BACK_OFFSET,
                            Constants.LEFT_BACK_CANCODER_REVERSED));

            backRight = new SwerveModule(
                    new SwerveModuleIOReal(
                            Constants.Motors.RIGHT_BACK_SPEED,
                            Constants.Motors.RIGHT_BACK_DIRECTION,
                            Constants.RIGHT_BACK_SPEED_REVERSED,
                            Constants.RIGHT_BACK_DIRECTION_REVERSED,
                            Constants.Encoders.RIGHT_BACK,
                            Constants.RIGHT_BACK_OFFSET,
                            Constants.RIGHT_BACK_CANCODER_REVERSED));
        }

        resetAllEncoders();
        zeroGyro();

        kinematics = new SwerveDriveKinematics(
                new Translation2d(Constants.WHEEL_BASE / 2, Constants.TRACK_WIDTH / 2),
                new Translation2d(Constants.WHEEL_BASE / 2, -Constants.TRACK_WIDTH / 2),
                new Translation2d(-Constants.WHEEL_BASE / 2, Constants.TRACK_WIDTH / 2),
                new Translation2d(-Constants.WHEEL_BASE / 2, -Constants.TRACK_WIDTH / 2));

        poseEstimator = new SwerveDrivePoseEstimator(
                kinematics,
                getRotation2d(),
                getModulePosition(),
                new Pose2d(),
                stateStdDevs,
                visionMeasurementStdDevs);

        ShuffleboardTab tab = Shuffleboard.getTab("Swerve");
        tab.addString("Pose", this::getFormattedPose).withPosition(0, 0).withSize(2, 0);
        tab.add("Field", field2d).withPosition(2, 0).withSize(6, 4);

        try {
            config = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            System.err.println("Failed to load PathPlanner config: " + e.getMessage());
        }

        AutoBuilder.configure(
                this::getCurrentPose,
                this::resetPose,
                this::getSpeeds,
                this::driveRobotRelative,
                new PPHolonomicDriveController(
                        new PIDConstants(5, 0, 0),
                        new PIDConstants(3, 0, 0)),
                config,
                () -> {
                    var alliance = DriverStation.getAlliance();
                    return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
                },
                this);

        
    }

    public SwerveModulePosition[] getModulePosition() {
        return new SwerveModulePosition[] {
                frontLeft.getPosition(),
                frontRight.getPosition(),
                backLeft.getPosition(),
                backRight.getPosition()
        };
    }

    public SwerveModuleState[] getModuleStates() {
        return new SwerveModuleState[] {
                frontLeft.getState(),
                frontRight.getState(),
                backLeft.getState(),
                backRight.getState()
        };
    }

    public void snapSwervesToZero() {
        setModuleStates(
                new SwerveModuleState[] {
                        new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
                        new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
                        new SwerveModuleState(0.0, Rotation2d.fromDegrees(0)),
                        new SwerveModuleState(0.0, Rotation2d.fromDegrees(0))
                });
    }

    public double getHeading() {
        if (RobotBase.isSimulation() && driveSimulation != null) {
            return driveSimulation.getSimulatedDriveTrainPose().getRotation().getDegrees();
        }

        return Math.IEEEremainder(gyro.getYaw().getValueAsDouble(), 360);
    }

    public Rotation2d getRotation2d() {
        if (RobotBase.isSimulation() && driveSimulation != null) {
            return driveSimulation.getSimulatedDriveTrainPose().getRotation();
        }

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
        if (RobotBase.isSimulation() && driveSimulation != null) {
            pose = driveSimulation.getSimulatedDriveTrainPose();

            trajectoryTime += 0.02;

            robotTrajectoryHistory.add(
                    new Trajectory.State(
                            trajectoryTime,
                            0.0,
                            0.0,
                            pose,
                            0.0));

            if (robotTrajectoryHistory.size() > 500) {
                robotTrajectoryHistory.remove(0);
            }

            Trajectory robotHistoryTrajectory = new Trajectory(robotTrajectoryHistory);

            Logger.recordOutput("RobotPose", pose);
            Logger.recordOutput("RobotTrajectory", robotHistoryTrajectory);

            Pose3d[] fuelPoseArray = SimulatedArena.getInstance().getGamePiecesArrayByType("Fuel");
            fuelPublisher.set(fuelPoseArray);
        } 
        else {
            poseEstimator.update(getRotation2d(), getModulePosition());
            pose = poseEstimator.getEstimatedPosition();
        }

        Pose3d robotPose3d = new Pose3d(pose);

        field2d.setRobotPose(pose);
        publisher.set(robotPose3d);
        arrayPublisher.set(new Pose3d[] { robotPose3d });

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

        SmartDashboard.putNumber("FL Motor Position", frontLeft.getMotorPosition());
        SmartDashboard.putNumber("FR Motor Position", frontRight.getMotorPosition());
        SmartDashboard.putNumber("BL Motor Position", backLeft.getMotorPosition());
        SmartDashboard.putNumber("BR Motor Position", backRight.getMotorPosition());

        SmartDashboard.putBoolean("Slow Mode Enabled", isSlowMode());

        SmartDashboard.putNumber("Maple X", driveSimulation.getSimulatedDriveTrainPose().getX());
        SmartDashboard.putNumber("Maple Y", driveSimulation.getSimulatedDriveTrainPose().getY());
    }

    @Override
    public void simulationPeriodic() {
        if (!RobotBase.isSimulation() || driveSimulation == null) {
            return;
        }

        SimulatedArena.getInstance().simulationPeriodic();
    }

    public void spawnFuel() {
        if (hasSpawnedFuel)
            SimulatedArena.getInstance().clearGamePieces();

        for (int row = 0; row < 30; row++) {
            double yOffset = row * 0.154;

            for (double[] fuelPose : Constants.SimulationConstants.fuelPoseArray) {
                double x = fuelPose[0];
                double y = fuelPose[1] - yOffset;

                SimulatedArena.getInstance().addGamePiece(
                        new RebuiltFuelOnField(new Translation2d(x, y)));
            }
        }

        hasSpawnedFuel = true;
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

    private String getFormattedPose() {
        Pose2d currentPose = getCurrentPose();

        return String.format(
                "(%.2f, %.2f) %.2f°",
                currentPose.getX(),
                currentPose.getY(),
                currentPose.getRotation().getDegrees());
    }

    public Pose2d getCurrentPose() {
        if (RobotBase.isSimulation() && driveSimulation != null) {
            return driveSimulation.getSimulatedDriveTrainPose();
        }

        return poseEstimator.getEstimatedPosition();
    }

    public void resetPose(Pose2d pose) {
        if (RobotBase.isSimulation() && driveSimulation != null) {
            driveSimulation.setSimulationWorldPose(pose);
        }

        poseEstimator.resetPosition(getRotation2d(), getModulePosition(), pose);
    }

    public SwerveDriveSimulation getDriveSimulation() {
        return driveSimulation;
    }

    public void shootingDirectionLock() {
        setModuleStates(
                new SwerveModuleState[] {
                        new SwerveModuleState(0.01, Rotation2d.fromDegrees(45)),
                        new SwerveModuleState(0.01, Rotation2d.fromDegrees(-45)),
                        new SwerveModuleState(0.01, Rotation2d.fromDegrees(-45)),
                        new SwerveModuleState(0.01, Rotation2d.fromDegrees(45))
                });
    }

    public void toggleSlowMode() {
        Constants.isSlow = !Constants.isSlow;
    }

    public AbstractDriveTrainSimulation getDriveTrainSimulation() {
        return driveSimulation;
    }

    public void respawnFuel() {
        hasSpawnedFuel = false;
        spawnFuel();
    }

    public boolean isSlowMode() {
        return Constants.isSlow;
    }

    public boolean isFieldCentric() {
        return Constants.isFieldCentric;
    }

    public double getZSpeed() {
        if (RobotBase.isSimulation()) {
            return 0.0;
        }

        return Units.degreesToRadians(
                gyro.getAngularVelocityZWorld().getValueAsDouble());
    }

    public void drive(
            double xSpeed,
            double ySpeed,
            double rotSpeed,
            boolean isFieldCentric) {
        ChassisSpeeds chassisSpeeds;

        if (isFieldCentric) {
            chassisSpeeds = ChassisSpeeds.fromFieldRelativeSpeeds(
                    xSpeed * Constants.TELEOP_MAX_SPEED_MPS,
                    ySpeed * Constants.TELEOP_MAX_SPEED_MPS,
                    rotSpeed * Constants.TELEOP_MAX_ANGULAR_SPEED_PER_SEC,
                    getRotation2d());
        } else {
            chassisSpeeds = new ChassisSpeeds(
                    xSpeed * Constants.TELEOP_MAX_SPEED_MPS,
                    ySpeed * Constants.TELEOP_MAX_SPEED_MPS,
                    rotSpeed * Constants.TELEOP_MAX_ANGULAR_SPEED_PER_SEC);
        }

        driveRobotRelative(chassisSpeeds);
    }
}