package frc.robot.subsystems.ShooterIO;

public interface ShooterIO {
        void stop();

        void setShooterDuty(double percentOut);

        double getShooterCurrent();

        boolean launchFuel(double distance);

        void loadFuelFromIntake();

        default void periodic() {
        }
}