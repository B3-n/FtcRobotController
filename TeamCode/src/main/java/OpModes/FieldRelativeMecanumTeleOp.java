package OpModes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import Commands.AutoAim;
import Subsystems.LimelightVision;
import Subsystems.Turret;
import Utils.Constants;
import Commands.*;




import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;


import Subsystems.FourWheelEncoderDrive;


@TeleOp(name = "Field Centric Teleop", group = "TeleOp")
public class FieldRelativeMecanumTeleOp extends OpMode {


    private FourWheelEncoderDrive driveSubsystem;
    Turret turret;
    LimelightVision limelightVision;




    @Override
    public void init() {
        driveSubsystem = new FourWheelEncoderDrive(hardwareMap);
        driveSubsystem.initDriveWheels();
        driveSubsystem.initIMU();
        driveSubsystem.initRaw();

        turret = new Turret(hardwareMap);
        turret.initFlywheel();
        turret.initTurret();
        turret.initHood();

        limelightVision = new LimelightVision(hardwareMap, () -> driveSubsystem.getHeadingDegrees());
        limelightVision.externalInit();

        CommandScheduler.getInstance().registerSubsystem(limelightVision);
        new Trigger(() -> gamepad1.left_trigger > 0.1)
                .whileActiveContinuous(new AutoAim(turret));

    }

    @Override
    public void loop() {
        CommandScheduler.getInstance().run();
        
        telemetry.addLine("Press A to reset Yaw");
        telemetry.addLine("Hold left bumper to drive robot-relative");
        telemetry.addLine("Left stick: move | Right stick X: rotate");

        if (gamepad1.a) {
            driveSubsystem.resetYaw();
        }

        double forward = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x;
        double rotate = gamepad1.right_stick_x;
        double intakePower = gamepad1.right_stick_y;

        double k = 0.7;
        double scale = Math.exp(k) - 1.0;
        
        if (Math.abs(intakePower) < 0.05) { // deadzone
            intakePower = 0.0;
        } else {
            double sign = Math.signum(intakePower);
            intakePower = sign * ((Math.exp(k * Math.abs(intakePower)) - 1.0) / scale);
        }
        
        if (gamepad1.left_bumper) {
            driveRobotRelative(forward, right, rotate);
        } else {
            driveFieldRelative(forward, right, rotate);
        }

        // Example intake control on the shared XEncoder port (open-loop)
        driveSubsystem.setIntake(intakePower);
    }

    @Override
    public void stop() {
        driveSubsystem.rawStop();
        driveSubsystem.setIntake(0.0);
        CommandScheduler.getInstance().reset();
    }

    private void driveFieldRelative(double forward, double right, double rotate) {
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);

        double yaw = driveSubsystem.getHeading();
        theta = AngleUnit.normalizeRadians(theta - yaw);

        double newForward = r * Math.sin(theta);
        double newRight = r * Math.cos(theta);

        driveRobotRelative(newForward, newRight, rotate);
    }

    private void driveRobotRelative(double forward, double right, double rotate) {
        double frontLeftPower  = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower  = forward + right - rotate;
        double backLeftPower   = forward - right + rotate;

        double maxPower = 1.0;
        double maxSpeed = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        double scale = maxSpeed / maxPower;
        driveSubsystem.rawDrive(
                frontLeftPower * scale,
                frontRightPower * scale,
                backLeftPower * scale,
                backRightPower * scale
        );
    }
}
