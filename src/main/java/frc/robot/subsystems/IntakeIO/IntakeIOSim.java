package frc.robot.subsystems.IntakeIO;

import static edu.wpi.first.units.Units.Meters;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.subsystems.ShooterIO.ShooterIOSim;

public class IntakeIOSim implements IntakeIO {
  private final IntakeSimulation intakeSimulation;

  public IntakeIOSim(
      AbstractDriveTrainSimulation driveTrainSim,
      ShooterIOSim shooterSim) {

    intakeSimulation = IntakeSimulation.OverTheBumperIntake(
        "Fuel",
        driveTrainSim,
        Meters.of(0.78),
        Meters.of(0.18),
        IntakeSimulation.IntakeSide.FRONT,
        25);
  }

  @Override
  public void setIntakeDuty(double percentOut) {
    setRunning(Math.abs(percentOut) > 0.05);
  }

  @Override
  public boolean transferFuelToShooter() {
    boolean transferred = intakeSimulation.obtainGamePieceFromIntake();

    return transferred;
  }

  @Override
  public void setRunning(boolean runIntake) {
    if (runIntake) {
      intakeSimulation.startIntake();
    } else {
      intakeSimulation.stopIntake();
    }
  }

  @Override
  public boolean isFuelInsideIntake() {
    return intakeSimulation.getGamePiecesAmount() > 0;
  }

  @Override
  public void preloadFuel(int amount) {
    for (int i = 0; i < amount; i++) {
      intakeSimulation.addGamePieceToIntake();
    }
  }

  @Override
  public void periodic() {
    intakeSimulation.startIntake();
      if (DriverStation.isAutonomous() && RobotBase.isSimulation()) {
        this.preloadFuel(5);
      }
    
    SmartDashboard.putNumber("Sim Intake Fuel Count", intakeSimulation.getGamePiecesAmount());
  }
}