package frc.robot.subsystems;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.ShooterIO.ShooterIO;

public class Shooter extends SubsystemBase {
  private final ShooterIO io;

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  public void setShooterDuty(double speed) {
    io.setShooterDuty(speed);
  }

  public void stop() {
    io.setShooterDuty(0);
  }
  
  public boolean launchFuel(double distance) {
    return io.launchFuel(distance);
  }

  public void forceLoadFuelForTesting() {
    if (io instanceof frc.robot.subsystems.ShooterIO.ShooterIOSim sim) {
      sim.forceLoadFuelForTesting();
    }
  }

  public void loadFuelFromIntake() {
    io.loadFuelFromIntake();
  }

  @Override
  public void periodic() {
    io.periodic();
  }
  
}