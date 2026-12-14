package Subsystems;

import android.graphics.Canvas;
import android.util.Size;

import com.arcrobotics.ftclib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Const;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.opencv.core.Mat;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

import Utils.ColourProcessor;
import Utils.Constants;

public class Vision extends SubsystemBase {

    HardwareMap m_hardwareMap;
    WebcamName Webcam1;
    ColourProcessor exampleProcessor;
    AprilTagProcessor aprilTagProcessor;
    VisionPortal visionPortal;
    static Size cameraResolution = new Size(640,480);

    public Vision(HardwareMap hardwareMap) {
        m_hardwareMap = hardwareMap;
    }

    public void externalInit() {
        exampleProcessor = new ColourProcessor();
        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)
                .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                .setCameraPose(
                        new Position(DistanceUnit.INCH, 0, 0, 0, 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, 0, 0, 0, 0)
                )
                .build();
        Webcam1 = m_hardwareMap.get(WebcamName.class, "Webcam 1");
        visionPortal = new VisionPortal.Builder()
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .setCamera(Webcam1)
                .addProcessor(exampleProcessor)
                .addProcessor(aprilTagProcessor)
                .setCameraResolution(cameraResolution)
                .build();

        FtcDashboard.getInstance().startCameraStream(visionPortal, 0);
        //telemetry = FtcDashboard.getInstance().getTelemetry();
    }

    public static double aprilRange;
    public static double aprilBearing;
    public static double aprilElevation;
    public static double aprilDistance;

    public void periodic() {
        aprilBearing = 0;
        List<AprilTagDetection> currentDetections = aprilTagProcessor.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                aprilRange = cluster.ftcPose.range;
                aprilBearing = cluster.ftcPose.bearing + Constants.Offset.turretCameraOffset;
                aprilElevation = cluster.ftcPose.elevation + 45;
                aprilDistance = aprilRange * Math.cos(aprilElevation * 2 * Math.PI / 360);
            }
        }
    }
}
