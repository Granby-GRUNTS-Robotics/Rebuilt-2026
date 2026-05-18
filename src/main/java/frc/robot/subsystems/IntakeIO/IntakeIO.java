package frc.robot.subsystems.IntakeIO;

public interface IntakeIO {
    void setIntakeDuty(double percentOut);

    void setRunning(boolean runIntake);

    void preloadFuel(int amount);
    
    boolean isFuelInsideIntake();

    boolean transferFuelToShooter();

    default void periodic() {
    }
}