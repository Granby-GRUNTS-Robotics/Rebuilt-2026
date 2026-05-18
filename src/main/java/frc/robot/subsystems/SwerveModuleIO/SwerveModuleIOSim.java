package frc.robot.subsystems.SwerveModuleIO;

import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Volts;

import org.ironmaple.simulation.drivesims.SwerveModuleSimulation;
import org.ironmaple.simulation.motorsims.SimulatedMotorController;


import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.Constants;

public class SwerveModuleIOSim implements SwerveModuleIO {
  private final SwerveModuleSimulation moduleSim;
  private final SimulatedMotorController.GenericMotorController driveController;
  private final SimulatedMotorController.GenericMotorController steerController;

  public SwerveModuleIOSim(SwerveModuleSimulation moduleSim) {
    this.moduleSim = moduleSim;

    driveController = moduleSim.useGenericMotorControllerForDrive();
    steerController = moduleSim.useGenericControllerForSteer();
  }
  
  @Override
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
      moduleSim.getDriveWheelFinalPosition().in(Radians) * (Constants.WHEEL_DIAMETER / 2.0),
      moduleSim.getSteerAbsoluteFacing());
  }

  @Override
  public SwerveModuleState getState() {
    return moduleSim.getCurrentState();
  }

  @Override
  public void setDesiredState(SwerveModuleState desiredState) {
    desiredState.optimize(moduleSim.getSteerAbsoluteFacing());

    double drivePercent = desiredState.speedMetersPerSecond / Constants.MAX_SPEED_MPS;

    drivePercent = Math.max(-1.0, Math.min(1.0, drivePercent));

    driveController.requestVoltage(
        Volts.of(drivePercent * 12.0));

    double currentAngleRad = moduleSim.getSteerAbsoluteFacing().getRadians();

    double targetAngleRad = desiredState.angle.getRadians();

    double error = Math.IEEEremainder(
        targetAngleRad - currentAngleRad,
        2.0 * Math.PI);

    double steerVoltage = Constants.kP_STEERING * error * 12.0;

    steerVoltage = Math.max(-12.0, Math.min(12.0, steerVoltage));

    steerController.requestVoltage(
        Volts.of(steerVoltage));
  }


  @Override
  public void resetEncoders() {
  }

@Override
public void stop() {
    driveController.requestVoltage(Volts.of(0.0));
    steerController.requestVoltage(Volts.of(0.0));
} 

  @Override
  public double getAbsoluteEncoderAngle() {
    return moduleSim.getSteerAbsoluteFacing().getRotations();
  }

  @Override
  public double getDirectionPosition() {
    return moduleSim.getSteerAbsoluteFacing().getRadians();
  }

  @Override
  public double getMotorPosition() {
    return moduleSim.getSteerAbsoluteFacing().getRotations();
  }
}