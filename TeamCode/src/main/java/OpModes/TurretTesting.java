package OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import Commands.AutoAim;
import Commands.SpinSpin;
import Commands.TurretSpin;
import Subsystems.Turret;
import Subsystems.Vision;
import Utils.Constants;

@TeleOp(name = "TurretTesting", group = "TeleOp")
public class TurretTesting extends LinearOpMode {
    Turret turret;
    Vision vision;

    @Override
    public void runOpMode() {

        FtcDashboard dashboard = FtcDashboard.getInstance();

        turret = new Turret(hardwareMap);
        turret.initFlywheel();
        turret.initTurret();

        vision = new Vision(hardwareMap);
        vision.externalInit();

        /*new Trigger(() -> gamepad1.dpad_left)
                .whileActiveContinuous(new TurretSpin(turret))
                .whenActive(new InstantCommand(() -> Constants.Turret.targetPos -= 1));

        new Trigger(() -> gamepad1.dpad_right)
                .whileActiveContinuous(new TurretSpin(turret))
                .whenActive(new InstantCommand(() -> Constants.Turret.targetPos += 1));

        new Trigger(() -> gamepad1.right_trigger > 0.1)
                .whileActiveContinuous(new SpinSpin(turret));

        new Trigger(() -> gamepad1.y)
                .whenActive(new InstantCommand(() -> Constants.Speeds.flyWheelSpeed += 1));

        new Trigger(() -> gamepad1.x)
                .whenActive(new InstantCommand(() -> Constants.Speeds.flyWheelSpeed -= 1));
         */

        new Trigger(() -> gamepad1.left_trigger > 0.1)
                .whileActiveContinuous(new AutoAim(turret));

        waitForStart();

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("TARGET RPS: ", Constants.Speeds.startSpeed + 0.3 * Vision.aprilDistance);
            packet.put("ACTUAL RPS: ", Turret.realVelo/Constants.Speeds.fakeTele);
            packet.put("TARGET BEARING: ", Turret.turTest + Vision.aprilBearing);
            packet.put("ACTUAL BEARING: ", Turret.turTest);
            dashboard.sendTelemetryPacket(packet);
        }

        CommandScheduler.getInstance().reset();
    }
}
