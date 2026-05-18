package frc.robot.subsystems;

import frc.robot.subsystems.SwerveModuleIO.SwerveModuleIO;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;


public class SwerveModule {
  private final SwerveModuleIO io;

  public SwerveModule(SwerveModuleIO io) {
    this.io = io;
  }


  public SwerveModulePosition getPosition() {
    return io.getPosition();
  }

  public SwerveModuleState getState() {
    return io.getState();
  }

  public void setDesiredState(SwerveModuleState state) {
    io.setDesiredState(state);
  }

  public void resetEncoders() {
    io.resetEncoders();
  }

  public void stop() {
    io.stop();
  }

  public double getAbsoluteEncoderAngle() {
    return io.getAbsoluteEncoderAngle();
  }

  public double getDirectionPosition() {
    return io.getDirectionPosition();
  }

  public double getMotorPosition() {
    return io.getMotorPosition();
  }

}