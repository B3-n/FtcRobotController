package Commands;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import Subsystems.FourWheelEncoderDrive;
import Subsystems.PositionEstimator;

public class AutonomousDrive extends SequentialCommandGroup {
  double speed = 0.3; //raise to 1 in final release
    public AutonomousDrive(PositionEstimator positionEstimator, FourWheelEncoderDrive driveSubsystem) {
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
          
                new PointDrive(positionEstimator, driveSubsystem, speed, 0, 5, 90, 5)
        );
    }
}
