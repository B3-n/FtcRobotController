package Subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.bosch.BHI260IMU;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.arcrobotics.ftclib.hardware.motors.Motor;
import com.arcrobotics.ftclib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class FourWheelEncoderDrive extends SubsystemBase {

    Motor frontLeft, backLeft, frontRight, backRight;
    //Note that XEncoder has the intake motor but the x deadwheel
    Motor XEncoder, YEncoder;
    // MotorEx.Encoder frontLeft_encoder, backLeft_encoder, frontRight_encoder, backRight_encoder;
    private IMU imu;
    // private MecanumDriveOdometry odometry;

    static final double     COUNTS_PER_MOTOR_REV    = 537.7 ;    // eg: TETRIX Motor Encoder
    static final double     DRIVE_GEAR_REDUCTION    = 1.0 ;     // No External Gearing.
    static final double     WHEEL_DIAMETER_INCHES   = 4.1 ;     // For figuring circumference
    static final double     COUNTS_PER_INCH         = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * 3.1415);

    static final double COUNTS_PER_ENCODER_REV = 2000;
    static final double ENCODER_DIAMETER_INCHES = 1.259;
    static final double ENCODER_COUNTS_PER_INCH = COUNTS_PER_ENCODER_REV / (ENCODER_DIAMETER_INCHES * 3.14159265);
    

    
    HardwareMap m_hardwareMap;

    public FourWheelEncoderDrive(HardwareMap hardwareMap) {
        m_hardwareMap = hardwareMap;
    }

    public void initDriveWheels() {
        frontLeft = new Motor(m_hardwareMap, "FrontLeft", Motor.GoBILDA.RPM_312);
        frontRight = new Motor(m_hardwareMap, "FrontRight", Motor.GoBILDA.RPM_312);
        backLeft = new Motor(m_hardwareMap, "BackLeft", Motor.GoBILDA.RPM_312);
        backRight = new Motor(m_hardwareMap, "BackRight", Motor.GoBILDA.RPM_312);

        XEncoder = new Motor(m_hardwareMap, "XEncoder", Motor.GoBILDA.RPM_1150);
        YEncoder = new Motor(m_hardwareMap, "YEncoder", Motor.GoBILDA.RPM_312);

        frontLeft.setInverted(true);
        backLeft.setInverted(true);
        XEncoder.setInverted(true);
        YEncoder.setInverted(true);

        frontLeft.stopAndResetEncoder();
        frontRight.stopAndResetEncoder();
        backLeft.stopAndResetEncoder();
        backRight.stopAndResetEncoder();

        frontLeft.setRunMode(Motor.RunMode.VelocityControl);
        frontRight.setRunMode(Motor.RunMode.VelocityControl);
        backLeft.setRunMode(Motor.RunMode.VelocityControl);
        backRight.setRunMode(Motor.RunMode.VelocityControl);

        frontLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        XEncoder.stopAndResetEncoder();
        YEncoder.stopAndResetEncoder();
        XEncoder.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        YEncoder.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeft.setPositionCoefficient(0.05);
        frontRight.setPositionCoefficient(0.05);
        backLeft.setPositionCoefficient(0.05);
        backRight.setPositionCoefficient(0.05);

        frontLeft.setPositionTolerance(15);
        frontRight.setPositionTolerance(15);
        backLeft.setPositionTolerance(15);
        backRight.setPositionTolerance(15);
    }

    public void initIMU() {
        this.imu = m_hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
    }

    public void resetYaw() {
        this.imu.resetYaw();
    }

    // Failed to set up Odometry
    /*public void odometrySetup() {
        // Adjust these numbers based on wheel diameter and motor gear ratio
        double distancePerPulse = (Math.PI * 3.78) / 537.7;
        odometry = new MecanumDriveOdometry(kinematics, Rotation2d.fromDegrees(getHeading()));
    }

    public void periodic() {}*/

    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    double speed;

    public void encoderDrive(double speed, double lfInches, double rfInches, double lbInches, double rbInches) {
        this.speed = speed;

        int lfTarget;
        int rfTarget;
        int lbTarget;
        int rbTarget;

        // Determine new target position, and pass to motor controller
        lfTarget = frontLeft.getCurrentPosition() + (int)(lfInches * COUNTS_PER_INCH);
        rfTarget = frontRight.getCurrentPosition() + (int)(rfInches * COUNTS_PER_INCH);
        lbTarget = backLeft.getCurrentPosition() + (int)(lbInches * COUNTS_PER_INCH);
        rbTarget = backRight.getCurrentPosition() + (int)(rbInches * COUNTS_PER_INCH);

        frontLeft.setTargetPosition(lfTarget);
        frontRight.setTargetPosition(rfTarget);
        backLeft.setTargetPosition(lbTarget);
        backRight.setTargetPosition(rbTarget);

        // Turn On PositionControl
        frontLeft.setRunMode(Motor.RunMode.PositionControl);
        frontRight.setRunMode(Motor.RunMode.PositionControl);
        backLeft.setRunMode(Motor.RunMode.PositionControl);
        backRight.setRunMode(Motor.RunMode.PositionControl);
    }

    public void updateEncoderDrive() {
        frontLeft.set(Math.abs(speed));
        frontRight.set(Math.abs(speed));
        backLeft.set(Math.abs(speed));
        backRight.set(Math.abs(speed));
    }

    /*public void periodic() {
        updateEncoderDrive();
    }*/

    public void initRaw() {
        frontLeft.setRunMode(Motor.RunMode.RawPower);
        frontRight.setRunMode(Motor.RunMode.RawPower);
        backLeft.setRunMode(Motor.RunMode.RawPower);
        backRight.setRunMode(Motor.RunMode.RawPower);
    }

    public void rawDrive(double lf, double rf, double lb, double rb) {
        frontLeft.set(lf);
        frontRight.set(rf);
        backLeft.set(lb);
        backRight.set(rb);
    }

    public void rawStop() {
        frontLeft.set(0);
        frontRight.set(0);
        backLeft.set(0);
        backRight.set(0);
    }

    public boolean isDriveFinished() {
        return frontLeft.atTargetPosition() && frontRight.atTargetPosition()
                && backLeft.atTargetPosition() && backRight.atTargetPosition();
    }

    public void setIntake(double speed) {
        XEncoder.motor.setPower(-speed);
    }

    public void stopDrive() {
        // Stop all motion;
        frontLeft.stopMotor();
        frontRight.stopMotor();
        backLeft.stopMotor();
        backRight.stopMotor();

        // Turn off PositionControl
        frontLeft.setRunMode(Motor.RunMode.VelocityControl);
        frontRight.setRunMode(Motor.RunMode.VelocityControl);
        backLeft.setRunMode(Motor.RunMode.VelocityControl);
        backRight.setRunMode(Motor.RunMode.VelocityControl);
        
    }
}
