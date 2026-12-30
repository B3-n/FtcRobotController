package Subsystems;

import static Subsystems.FourWheelEncoderDrive.ENCODER_COUNTS_PER_INCH;

public class PositionEstimator {

    FourWheelEncoderDrive m_driveSubsystem;
    double prevXEncoder;
    double prevYEncoder;
    double xPosition;
    double yPosition;
    double m_angle;

    public static double telemetryX, telemetryY;

    public void setPosition(double x, double y,FourWheelEncoderDrive driveSubsystem) {
        xPosition = x;
        yPosition = y;
        telemetryX = x;
        telemetryY = y;

        if (driveSubsystem != null) {
            prevXEncoder = driveSubsystem.XEncoder.getCurrentPosition();
            prevYEncoder = driveSubsystem.YEncoder.getCurrentPosition();
        }
    }

    public double[] updatePosition(FourWheelEncoderDrive driveSubsystem, double angle) {
        m_driveSubsystem = driveSubsystem;
        m_angle = angle;
        m_angle += 360 + 90;
        m_angle %= 360;
        m_angle /= 360;
        m_angle *= 2 * Math.PI;

        double currentXDistance = m_driveSubsystem.XEncoder.getCurrentPosition();
        double currentYDistance = m_driveSubsystem.YEncoder.getCurrentPosition();
        
        double xDistance = (currentXDistance - prevXEncoder) / ENCODER_COUNTS_PER_INCH;
        double yDistance = (currentYDistance - prevYEncoder) / ENCODER_COUNTS_PER_INCH;

        prevXEncoder = currentXDistance;
        prevYEncoder = currentYDistance;

        xPosition += yDistance * Math.cos(m_angle) + xDistance * Math.cos(m_angle - Math.PI / 2);
        yPosition += yDistance * Math.sin(m_angle) + xDistance * Math.sin(m_angle - Math.PI / 2);

        double[] position;
        position = new double[2];

        telemetryX = xPosition;
        telemetryY = yPosition;

        position[0] = xPosition;
        position[1] = yPosition;

        return position;
    }
}
