package Commands;

import Subsystems.LimelightVision;
import Subsystems.Turret;
import Subsystems.LogitechVision;
import Utils.Constants;

import com.arcrobotics.ftclib.command.CommandBase;

public class AutoAim extends CommandBase {
    private final Turret m_turret;

    public AutoAim(Turret turret) {
        m_turret = turret;
    }

    @Override
    public void execute() {
        m_turret.runFlywheel(Constants.Speeds.startSpeed + Constants.Tuning.dFlywheel * LimelightVision.aprilDistance);
        m_turret.spinTurret(Turret.turTest + LimelightVision.aprilBearing);
        m_turret.spinHood(Constants.Tuning.hoodZero + Constants.Tuning.dHood * LimelightVision.aprilDistance);
    }

    @Override
    public void end(boolean interrupted) {
        m_turret.stopFlywheel();
        m_turret.stopTurret();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
