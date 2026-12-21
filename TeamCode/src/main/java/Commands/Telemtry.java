package Commands;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Telemtry {

    private final Telemetry telemetry;
    double m_xRobotPosition, m_yRobotPosition, m_heading, m_x, m_y, m_turn, m_leftFront, m_rightFront, m_leftBack, m_rightBack;

    public Telemtry(Telemetry telemetry, double xRobotPosition, double yRobotPosition, double heading, double x, double y, double turn, double leftFront, double rightFront, double leftBack, double rightBack) {
        this.telemetry = telemetry;
        m_xRobotPosition = xRobotPosition;
        m_yRobotPosition = yRobotPosition;
        m_heading = heading;
        m_x = x;
        m_y = y;
        m_turn = turn;
        m_leftFront = leftFront;
        m_rightFront = rightFront;
        m_leftBack = leftBack;
        m_rightBack = rightBack;
    }

    public void telemetryCall() {
        telemetry.addData("xPosition", m_xRobotPosition);
        telemetry.addData("yPosition", m_yRobotPosition);
        telemetry.addData("lfPower", m_leftFront);
        telemetry.addData("rfPower", m_rightFront);
        telemetry.addData("lbPower", m_leftBack);
        telemetry.addData("rbPower", m_rightBack);
        telemetry.update();
    }
}