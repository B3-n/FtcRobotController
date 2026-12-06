package Commands;

import Subsystems.Turret;
import Subsystems.Vision;
import Utils.Constants;

import com.arcrobotics.ftclib.command.CommandBase;

public class AutoAim extends CommandBase {
    private final Turret m_turret;

    public AutoAim(Turret turret) {
        m_turret = turret;
    }

    @Override
    public void execute() {
        m_turret.runFlywheel(Constants.Speeds.startSpeed + 0.3 * Vision.aprilDistance);
        m_turret.spinTurret(Turret.turTest + Vision.aprilBearing);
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
