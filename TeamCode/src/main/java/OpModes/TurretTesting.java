package OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import Commands.AutoAim;
import Subsystems.LimelightVision;
import Subsystems.Turret;
import Subsystems.LogitechVision;
import Utils.Constants;
import Commands.*;
import Subsystems.FourWheelEncoderDrive;

@TeleOp(name = "TurretTesting", group = "TeleOp")
public class TurretTesting extends LinearOpMode {
    Turret turret;
    LimelightVision limelightVision;
    private FourWheelEncoderDrive driveSubsystem;

    @Override
    public void runOpMode() {

        FtcDashboard dashboard = FtcDashboard.getInstance();
        driveSubsystem = new FourWheelEncoderDrive(hardwareMap);
        driveSubsystem.initIMU();

        turret = new Turret(hardwareMap);
        turret.initFlywheel();
        turret.initTurret();
        turret.initHood();

        limelightVision = new LimelightVision(hardwareMap, () -> driveSubsystem.getHeadingDegrees());
        limelightVision.externalInit();

        CommandScheduler.getInstance().registerSubsystem(limelightVision);

        /*new Trigger(() -> gamepad1.dpad_left)
                .whenActive(new InstantCommand(() -> Constants.Turret.targetPos -= 1));

        new Trigger(() -> gamepad1.dpad_right)
                .whenActive(new InstantCommand(() -> Constants.Turret.targetPos += 1));

        new Trigger(() -> gamepad1.right_trigger > 0.1)
                .whileActiveContinuous(new TurretSpin(turret));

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
            packet.put("Yaw deg", driveSubsystem.getHeadingDegrees());
            packet.put("MT2 null?", LimelightVision.botPoseMT2 == null);
            packet.put("Bot x from tags", LimelightVision.robotFieldXInches);
            packet.put("Bot y from tags", LimelightVision.robotFieldYInches);
            packet.put("Detections", LimelightVision.detections);
            packet.put("TARGET RPS: ", Constants.Speeds.startSpeed + 0.3 * LimelightVision.aprilDistance);
            packet.put("ACTUAL RPS: ", Turret.realVelo/Constants.Speeds.fakeTele);
            packet.put("TARGET BEARING: ", Turret.turTest + LimelightVision.aprilBearing);
            packet.put("ACTUAL BEARING: ", Turret.turTest);
            packet.put("HOOD ANGLE: ", 374 - 2.96 * LimelightVision.aprilDistance);
            packet.put("APRIL DISTANCE: ", LimelightVision.aprilDistance);
            packet.put("APRIL ELEVATION: ", LimelightVision.aprilElevation);
            packet.put("APRIL RANGE: ", LimelightVision.aprilRange);
            packet.put("X: ", LimelightVision.x);
            packet.put("Y: ", LimelightVision.y);
            packet.put("Z: ", LimelightVision.z);
            dashboard.sendTelemetryPacket(packet);
        }

        CommandScheduler.getInstance().reset();
    }
}
