package OpModes;

import android.graphics.Point;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import Subsystems.FourWheelEncoderDrive;
import Commands.PointDrive;
import Commands.AutonomousDrive;
import Commands.PathPlanner;
import Subsystems.LimelightVision;
import Subsystems.PositionEstimator;
import Commands.Telemtry;
import Subsystems.Turret;
import Utils.Constants;

@Autonomous(name = "Full auto v1", group = "Autonomous")
public class AutonomousOpMode extends CommandOpMode{

    FourWheelEncoderDrive driveSubsystem;
    AutonomousDrive pathPlanner;
    FtcDashboard dashboard;

    @Override
    public void initialize() {
        dashboard = FtcDashboard.getInstance();

        driveSubsystem = new FourWheelEncoderDrive(hardwareMap);
        Subsystems.PositionEstimator positionEstimator = new PositionEstimator();

        driveSubsystem.initDriveWheels();
        driveSubsystem.initIMU();

        pathPlanner = new AutonomousDrive(positionEstimator, driveSubsystem);
        schedule(pathPlanner);
    }

    @Override
    public void run() {
        super.run();

        Telemtry telemtry = new Telemtry(telemetry, PositionEstimator.telemetryX, PositionEstimator.telemetryY, 0,0,0,0, PointDrive.lfone,PointDrive.rfone,PointDrive.lbone,PointDrive.rbone);
        telemtry.telemetryCall();
    }
}
