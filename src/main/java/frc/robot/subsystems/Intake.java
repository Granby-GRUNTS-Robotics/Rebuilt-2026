package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.IntakeIO.IntakeIO;

public class Intake extends SubsystemBase {
  private final IntakeIO io;

  public Intake(IntakeIO io) {
    this.io = io;
  }

  public void setIntakeDuty(double percentOut) {
    io.setIntakeDuty(percentOut);
  }

  public void setRunning(boolean runIntake) {
    io.setRunning(runIntake);
  }
  
  public void preloadFuel(int amount) {
    io.preloadFuel(amount);
  }
  
  public boolean transferFuelToShooter() {
    return io.transferFuelToShooter();
  }

  @Override
  public void periodic() {
    io.periodic();
  }
}