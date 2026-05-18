package frc.robot.subsystems.ShooterIO;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnFly;
import org.littletonrobotics.junction.Logger;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants;
import frc.robot.subsystems.SwerveSubsystem;

public class ShooterIOSim implements ShooterIO {
  private final SwerveSubsystem swerve;

  private double launchVelocityMps = 0.0;
  private boolean hasFuelToLaunch = false;
  
  public ShooterIOSim(SwerveSubsystem swerve) {
    this.swerve = swerve;
  }

  @Override
  public void setShooterDuty(double speed) {

    if (Math.abs(speed - Constants.Shooter.hubShot) < 0.001) {
      launchVelocityMps = Constants.SimulationConstants.simHubShot;
    }

    else if (Math.abs(speed - Constants.Shooter.midShot) < 0.001) {
      launchVelocityMps = Constants.SimulationConstants.simRampShot;
    }

    else if (Math.abs(speed - Constants.Shooter.ladderShot) < 0.001) {
      launchVelocityMps = Constants.SimulationConstants.simLadderShot;
    }

    else {
      launchVelocityMps = Constants.SimulationConstants.simTrenchShot;
    }
  }
  @Override
  public void stop() {
    launchVelocityMps = 0.0;
  }

  @Override
  public double getShooterCurrent() {
    return Math.abs(launchVelocityMps) * 40.0;
  }

  public boolean isAtSpeed() {
    return Math.abs(launchVelocityMps) > 0.2;
  }

  public void forceLoadFuelForTesting() {
    hasFuelToLaunch = true;
  }

  @Override
  public void loadFuelFromIntake() {
    hasFuelToLaunch = true;
  }

  @Override
  public boolean launchFuel(double distance) {

    if (!hasFuelToLaunch) {
      System.out.println("No fuel loaded in shooter");
      return false;
    }

    if (!isAtSpeed()) {
      System.out.println("Shooter not at speed");
      return false;
    }

    hasFuelToLaunch = false;

    RebuiltFuelOnFly fuelOnFly = new RebuiltFuelOnFly(
        swerve.getCurrentPose().getTranslation(),
        new Translation2d(0.2, 0.0),
        swerve.getSpeeds(),
        swerve.getCurrentPose().getRotation(),
        Meters.of(0.4),
        MetersPerSecond.of(launchVelocityMps),
        Degrees.of(75)); // steeper than 60, less distance

    fuelOnFly.withProjectileTrajectoryDisplayCallBack(
        (pose3ds) -> Logger.recordOutput("SuccessfulShotFuel", pose3ds.toArray(Pose3d[]::new)),
        (pose3ds) -> Logger.recordOutput("UnsuccessfulFuelShot", pose3ds.toArray(Pose3d[]::new)));

    SimulatedArena.getInstance().addGamePieceProjectile(fuelOnFly);

    return true;
  }


  @Override
  public void periodic() {
    SmartDashboard.putNumber( "Shooter Sim Duty", launchVelocityMps);
    SmartDashboard.putBoolean("Shooter Sim Has Fuel", hasFuelToLaunch);
    SmartDashboard.putBoolean("Shooter Sim At Speed", isAtSpeed());
  }
}