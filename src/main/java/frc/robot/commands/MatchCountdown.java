package frc.robot.commands;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

public class MatchCountdown extends Command {
    
  private final GenericHID hid;

    public MatchCountdown(GenericHID hid) {
        this.hid = hid;

        System.out.println("----------- Match Countdown Started -----------");
    }

    @Override
    public void execute() {
       double matchTime = DriverStation.getMatchTime();
       int minutes = (int) matchTime / 60;
       int seconds = (int) matchTime % 60;

        SmartDashboard.putNumber("Raw Match Time", matchTime);

        if (matchTime < 0) {
            SmartDashboard.putString("Match Countdown", "N/A");
            SmartDashboard.putBoolean("Endgame", false);
            return;
        }

        if (DriverStation.isAutonomousEnabled()) {
            System.out.println("----------- Autonomous Period Started -----------");

            SmartDashboard.putString("Match Countdown", String.format("Autonomous period: %d:%02d", minutes, seconds));

            if(matchTime == 0) {
              System.out.println("----------- Autonomous Period Ended -----------");
            }
        } 
        
        else if (DriverStation.isTeleopEnabled()) {
          System.out.println("----------- TeleOp Period Started -----------");


            if(matchTime == 0) {
              System.out.println("----------- TeleOp Period Ended -----------");

            }
        } 

        else {
            SmartDashboard.putString("Match Countdown", "Disabled");
            SmartDashboard.putBoolean("Endgame", false);
            System.out.println("----------- Endgame Ended -----------");

            return;
        }


        SmartDashboard.putString("Match Countdown", String.format("TeleOp period: %d:%02d", minutes, seconds));

        boolean endgame = matchTime <= 30;
        SmartDashboard.putBoolean("Endgame", endgame);
        if(endgame) {
          System.out.println("----------- Endgame Started -----------");
          SmartDashboard.putString("Match Countdown", String.format("Endgame Period: %d:%02d", minutes, seconds));
        }
        startWarningRumbles(matchTime);
    }

    @Override
    public void end(boolean interrupted) {
        hid.setRumble(GenericHID.RumbleType.kBothRumble, 0);
        System.out.println("----------- Match Countdown Ended -----------");
    }

    public void startWarningRumbles(double timeRemaining) {
       /* convert double to int for pulse */
      int timeLeft = (int) Math.ceil(timeRemaining);

       /* rumble controller from 30-28s */
      boolean endgameStartRumble = timeRemaining <= 30 && timeRemaining >= 25;
       /* rumbles controller (pulses) once per sec from 15-13s */
      boolean endgameHalfRumble = timeLeft <= 15 && timeLeft >= 13;
       /* rumbles controller (pulses) once per second from 5-1s */
      boolean finalWarningRumble = timeLeft <= 5 && timeLeft >= 1;

      
      double enableRumble = (endgameStartRumble || endgameHalfRumble || finalWarningRumble) ? 1.0 : 0.0;
      
      hid.setRumble(GenericHID.RumbleType.kBothRumble, enableRumble); 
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