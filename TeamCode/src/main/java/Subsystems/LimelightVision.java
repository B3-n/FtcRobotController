package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import java.util.List;

import Utils.Constants;

public class LimelightVision extends SubsystemBase {
    HardwareMap m_hardwareMap;
    Limelight3A limelight;

    public LimelightVision(HardwareMap hardwareMap) {
        m_hardwareMap = hardwareMap;
    }

    FtcDashboard dashboard;
    public void externalInit() {
        
        dashboard = FtcDashboard.getInstance();

        limelight = m_hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();
    }

    public static double aprilRange;
    public static double aprilBearing;
    public static double aprilElevation;
    public static double aprilDistance;

    public static double x, y, z;

    public void periodic() {
        aprilBearing = 0;

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();


            LLResultTypes.FiducialResult bestFiducial = null;
            double closest = Double.POSITIVE_INFINITY;
            int detections = 0;
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                Pose3D targetPose = fiducial.getTargetPoseCameraSpace();
                Position pos = targetPose.getPosition();
                double range = Math.hypot(Math.hypot(pos.x,pos.y),pos.z);
                if (range < closest) {
                    closest = range;
                    bestFiducial = fiducial;
                }
                detections++;
            }

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("April tag detections", detections);
            dashboard.sendTelemetryPacket(packet);
            
            
            Pose3D targetPose = bestFiducial.getTargetPoseCameraSpace();
            Position pos = targetPose.getPosition();
            
            x = DistanceUnit.METER.toInches(pos.x);
            y = DistanceUnit.METER.toInches(pos.y);
            z = DistanceUnit.METER.toInches(pos.z); 

            aprilRange = Math.hypot(Math.hypot(x,y),z);
            aprilBearing = -bestFiducial.getTargetXDegrees() + Constants.Offset.turretCameraOffset;
            aprilElevation = bestFiducial.getTargetYDegrees() + Constants.Offset.CameraPitch;

            double realZ = -y * Math.sin(Math.toRadians(Constants.Offset.CameraPitch)) + z * Math.cos(Math.toRadians(Constants.Offset.CameraPitch));
            aprilDistance = Math.hypot(x, realZ);
        
        }
    }
}
