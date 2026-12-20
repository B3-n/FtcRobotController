package OpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import Subsystems.FourWheelEncoderDrive;
import Commands.PathPlanner;
import Subsystems.PositionEstimator;
import Commands.Telemtry;

@Autonomous(name = "Follow Path", group = "Autonomous")
public class FollowPath extends CommandOpMode{

    FourWheelEncoderDrive driveSubsystem;
    PathPlanner pathPlanner;

    @Override
    public void initialize() {
        driveSubsystem = new FourWheelEncoderDrive(hardwareMap);
        Subsystems.PositionEstimator positionEstimator = new PositionEstimator();

        driveSubsystem.initDriveWheels();
        driveSubsystem.initIMU();

        pathPlanner = new PathPlanner(positionEstimator, driveSubsystem);
        schedule(pathPlanner);
    }
}
