package Subsystems;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.qualcomm.robotcore.hardware.Servo;


import org.opencv.video.TrackerNano_Params;

import OpModes.TurretTesting;
import Utils.Constants;
import Utils.TurnPID;

public class Turret extends SubsystemBase {
    Motor Flywheel;

    Motor Turret;

    Servo Hood;

    HardwareMap m_hardwareMap;

    public static double realVelo;

    public static double turTest;

    public static double turrTest;

    private static final double TICKS_PER_REV = 28.0;
    private static final double MAX_RPM = 6000.0;

    public Turret(HardwareMap hardwareMap) {
        m_hardwareMap = hardwareMap;
    }

    public void initFlywheel() {
        Flywheel = new MotorEx(m_hardwareMap, "Flywheel", TICKS_PER_REV, MAX_RPM);
        Flywheel.setRunMode(Motor.RunMode.VelocityControl);
        Flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        Flywheel.setVeloCoefficients(Constants.Flywheel.kP, Constants.Flywheel.kI, Constants.Flywheel.kD);
    }

    double flyS;

    public void runFlywheel(double desired) {
        flyS = desired / 91;
        Flywheel.set(flyS);
    }

    public void stopFlywheel() {
        Flywheel.stopMotor();
    }

    TurnPID TurretPID = new TurnPID(Constants.Turret.kP, Constants.Turret.kI, Constants.Turret.kD);

    public void initTurret() {
        Turret = new MotorEx(m_hardwareMap, "Turret", Motor.GoBILDA.RPM_312);
        Turret.setRunMode(Motor.RunMode.RawPower);
        Turret.stopAndResetEncoder();
    }

    ElapsedTime tTime = new ElapsedTime();

    double out;
    public static double currentTurret;

    //feed it degrees
    public void spinTurret(double desired) {
        double desiredClamped = Math.min(Math.max(desired, Constants.Offset.minimumTurretBearing), Constants.Offset.maximumTurretBearing);
        double desiredRad = desiredClamped * Math.PI / 180;
        double error = currentTurret - desiredRad;
        out = TurretPID.calculate(desiredRad, currentTurret, tTime);
        out = out + Math.copySign(Constants.Turret.kS, error);
        out = Math.min(1, out);
        out = Math.max(-1, out);
        Turret.set(out);
    }

    public void initHood() {
        Hood = m_hardwareMap.get(Servo.class, "Hood");
    }

    //feed it degrees
    public void spinHood(double desired) {
        double desiredPosition = desired / 300.0;
        Hood.setPosition(desiredPosition);
    }

    @Override
    public void periodic() {
        currentTurret = Turret.getCurrentPosition() * (2 * Math.PI) / (537.7 * 2.5);
        turTest = Turret.getCurrentPosition() * 360 / (537.7 * 2.5);
        turrTest = out;
        realVelo = Flywheel.getCorrectedVelocity();
    }

    public void stopTurret() {
        Turret.stopMotor();
    }
}

