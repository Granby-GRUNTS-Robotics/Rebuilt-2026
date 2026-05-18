package frc.robot.subsystems.SwerveModuleIO;

import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

public interface SwerveModuleIO {
    SwerveModulePosition getPosition();

    SwerveModuleState getState();

    void setDesiredState(SwerveModuleState desiredState);

    void resetEncoders();

    void stop();

    double getAbsoluteEncoderAngle();

    double getDirectionPosition();

    double getMotorPosition();
}