package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class MatchCountdown extends Command {

  private final GenericHID hid;

  public MatchCountdown(GenericHID hid) {
    this.hid = hid;
  }

  @Override
  public void initialize() {
    System.out.println("----------- Match Countdown Started -----------");
  }

  @Override
  public void execute() {
    double matchTime = DriverStation.getMatchTime();

    int minutes = (int) matchTime / 60;
    int seconds = (int) matchTime % 60;

    SmartDashboard.putNumber("Raw Match Time", matchTime);

    if (matchTime < 0) {
      SmartDashboard.putString("Match Countdown", "| Waiting for FMS or Practice Timer |");
      SmartDashboard.putBoolean("Endgame", false);
      hid.setRumble(GenericHID.RumbleType.kBothRumble, 0);

      return;
    }

    if (DriverStation.isDisabled()) {
      SmartDashboard.putString("Match Countdown", "Robot Disabled");
      SmartDashboard.putBoolean("Endgame", false);
      hid.setRumble(GenericHID.RumbleType.kBothRumble, 0);

      return;
    }

    else if (DriverStation.isAutonomousEnabled()) {
      SmartDashboard.putString("Match Countdown", String.format("Autonomous Period: %d:%02d", minutes, seconds));
      SmartDashboard.putBoolean("Endgame", false);
    }

    else if (DriverStation.isTeleopEnabled()) {
      SmartDashboard.putBoolean("Endgame", matchTime <= 30);

      if (matchTime <= 30) {
        SmartDashboard.putString("Match Countdown", String.format("Endgame Period: %d:%02d", minutes, seconds));
      }

      else {
        SmartDashboard.putString("Match Countdown", String.format("TeleOp Period: %d:%02d", minutes, seconds));
      }

    }

    else {
      SmartDashboard.putString("Match Countdown", "Test Mode Enabled");
      SmartDashboard.putBoolean("Endgame", false);
      hid.setRumble(GenericHID.RumbleType.kBothRumble, 0);

      return;
    }

    startWarningRumbles(matchTime);

  }

  @Override
  public void end(boolean interrupted) {
    hid.setRumble(GenericHID.RumbleType.kBothRumble, 0);
    System.out.println("----------- Match Countdown Ended -----------");
  }

  public void startWarningRumbles(double timeRemaining) {
    int timeLeft = (int) Math.ceil(timeRemaining);

    if (DriverStation.isTeleopEnabled()) {
      boolean endgameStartRumble = timeLeft <= 30 && timeLeft >= 27;
      boolean endgameHalfRumble = timeLeft <= 15 && timeLeft >= 13;
      boolean endgameEndRumble = timeLeft <= 5 && timeLeft >= 1;

      boolean rumbleEnabled = endgameStartRumble || endgameHalfRumble || endgameEndRumble;
      hid.setRumble(GenericHID.RumbleType.kBothRumble, rumbleEnabled ? 1.0 : 0.0);
    } 
    else {
      hid.setRumble(GenericHID.RumbleType.kBothRumble, 0.0);
    }

  }

  @Override
  public boolean isFinished() {
    return false;
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}