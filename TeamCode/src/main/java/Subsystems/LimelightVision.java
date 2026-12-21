package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

import Utils.Constants;

public class LimelightVision extends SubsystemBase {
    HardwareMap m_hardwareMap;
    Limelight3A limelight;

    public LimelightVision(HardwareMap hardwareMap) {
        m_hardwareMap = hardwareMap;
    }

    public void externalInit() {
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

            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                Pose3D targetPose = fiducial.getTargetPoseCameraSpace();
                Position pos = targetPose.getPosition();

                x = pos.x * 39.3701;
                y = pos.y * 39.3701;
                z = pos.z * 39.3701;

                aprilRange = Math.sqrt(x * x + y * y + z * z);
                aprilBearing = -fiducial.getTargetXDegrees() + Constants.Offset.turretCameraOffset;
                aprilElevation = fiducial.getTargetYDegrees() + 10;
                aprilDistance = Math.hypot(x, z);
            }
        }
    }
}
