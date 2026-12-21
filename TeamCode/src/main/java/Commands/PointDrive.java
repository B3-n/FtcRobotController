package Commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.robotcore.external.hardware.camera.Camera;

import Subsystems.FourWheelEncoderDrive;
import Subsystems.PositionEstimator;

import Utils.PIDController;
import Utils.TurnPID;

public class PointDrive extends CommandBase {

    ElapsedTime runtime = new ElapsedTime();
    private Camera camera;

    Subsystems.FourWheelEncoderDrive m_drive;

    PositionEstimator m_positionEstimator;

    double m_speed, m_xTarget, m_yTarget, m_turnTarget, m_timeoutS;

    PIDController xControl = new PIDController(0.1, 0.0, 0.0);
    PIDController yControl = new PIDController(0.1, 0.0, 0.0);
    TurnPID turnControl = new TurnPID(0.1, 0.0, 0.0);

    public PointDrive(PositionEstimator positionEstimator, FourWheelEncoderDrive drive, double speed, double xTarget, double yTarget, double turnTarget, double timeoutS) {
        m_positionEstimator = positionEstimator;
        m_drive = drive;
        m_speed = speed;
        m_xTarget = xTarget;
        m_yTarget = yTarget;
        m_turnTarget = turnTarget;
        m_timeoutS = timeoutS;

        addRequirements(m_drive);
    }

    public static double xRobotPosition, yRobotPosition, heading, x, y, turn, leftFront, rightFront, leftBack, rightBack;
    public static double lfone, rfone, lbone, rbone;

    @Override
    public void initialize() {
        runtime.reset();
        m_drive.initRaw();
    }

    @Override
    public void execute() {
        heading = m_drive.getHeading();
        double[] position = m_positionEstimator.updatePosition(m_drive, heading);
        xRobotPosition = position[0];
        yRobotPosition = position[1];

        x = xControl.calculate(m_xTarget, xRobotPosition, runtime);
        y = yControl.calculate(m_yTarget, yRobotPosition, runtime);
        turn = turnControl.calculate(m_turnTarget, heading, runtime);

        double robotR = 10.75;
        double turnD = Math.toRadians(turn) * robotR;

        // Rotate input vector by robot heading to achieve field-centric control
        double rotatedX = x * Math.cos(heading) + y * Math.sin(heading);
        double rotatedY = -x * Math.sin(heading) + y * Math.cos(heading);

        // Calculate individual motor powers
        leftFront = rotatedY + rotatedX;
        rightFront = rotatedY - rotatedX;
        leftBack = rotatedY - rotatedX;
        rightBack = rotatedY + rotatedX;

        leftFront = Math.min(leftFront, m_speed);
        rightFront = Math.min(rightFront, m_speed);
        leftBack = Math.min(leftBack, m_speed);
        rightBack = Math.min(rightBack, m_speed);

        leftFront = Math.max(leftFront, -m_speed);
        rightFront = Math.max(rightFront, -m_speed);
        leftBack = Math.max(leftBack, -m_speed);
        rightBack = Math.max(rightBack, -m_speed);

        lfone = leftFront;
        rfone = rightFront;
        lbone = leftBack;
        rbone = rightBack;

        m_drive.rawDrive(leftFront, rightFront, leftBack, rightBack);
        // m_drive.encoderDrive(m_speed, turnD, -turnD, turnD, -turnD);
    }

    @Override
    public void end(boolean interrupted) {
        m_drive.stopDrive();
    }

    @Override
    public boolean isFinished() {
        double distE = Math.hypot(m_xTarget - xRobotPosition, m_yTarget - yRobotPosition);
        double angleE = Math.abs(Math.toRadians(m_turnTarget) - heading);
        return (distE < 0.5 && angleE < Math.toRadians(2.0)) || runtime.seconds() >= m_timeoutS;
    }

    public void run() {}
}