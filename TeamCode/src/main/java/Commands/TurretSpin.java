package Commands;

import com.arcrobotics.ftclib.command.CommandBase;

import Subsystems.Turret;
import Utils.Constants;

public class TurretSpin extends CommandBase{
    private final Turret m_turret;

    public TurretSpin(Turret turret) {
        m_turret = turret;
    }

    @Override
    public void execute() {
        m_turret.spinTurret(Constants.Turret.targetPos);
    }

    @Override
    public void end(boolean interrupted) {
        m_turret.stopTurret();
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}
