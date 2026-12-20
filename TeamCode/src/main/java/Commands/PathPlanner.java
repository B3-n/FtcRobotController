package Commands;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import Subsystems.FourWheelEncoderDrive;
import Subsystems.PositionEstimator;

public class PathPlanner extends SequentialCommandGroup {
    public PathPlanner(PositionEstimator positionEstimator, FourWheelEncoderDrive driveSubsystem) {
        addCommands(
                /* Place movements here:
                new PointDrive(
                 position(positionEstimator)
                 subsystem(driveSubsystem),
                 speed(-1 to 1),
                 target(inches)(left/right),
                 target(inches)(up/down),
                 turn(degrees),
                 timeout(seconds)
                ) */
                new PointDrive(positionEstimator, driveSubsystem, 0.6, 1, 2, 0, 10)
        );
    }
}
