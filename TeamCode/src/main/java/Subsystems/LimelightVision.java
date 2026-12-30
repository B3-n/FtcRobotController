package Subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.function.DoubleSupplier;
import java.util.List;

import Utils.Constants;

public class LimelightVision extends SubsystemBase {
    HardwareMap m_hardwareMap;
    Limelight3A limelight;
    DoubleSupplier yawSupplier;

    public LimelightVision(HardwareMap hardwareMap, DoubleSupplier yawSupplier) {
        m_hardwareMap = hardwareMap;
        this.yawSupplier = yawSupplier;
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
    public static int detections;

    public static double x, y, z;

    public static Pose3D botPoseMT2;
    public static double robotFieldXInches, robotFieldYInches,robotHeadingDeg;

    public void periodic() {
        aprilBearing = 0;
        detections = 0;
        if (yawSupplier != null) {
            limelight.updateRobotOrientation(yawSupplier.getAsDouble());
        }
        
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            Pose3D mt2 = result.getBotpose_MT2();
            if (mt2 != null) {
                botPoseMT2 = mt2;
                robotFieldXInches = DistanceUnit.METER.toInches(mt2.getPosition().x);
                robotFieldYInches = DistanceUnit.METER.toInches(mt2.getPosition().y);
                robotHeadingDeg = mt2.getOrientation().getYaw();
            }

            
            List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
            LLResultTypes.FiducialResult bestFiducial = null;
            double closest = Double.POSITIVE_INFINITY;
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

            
            
            Pose3D targetPose = bestFiducial.getTargetPoseCameraSpace();
            Position pos = targetPose.getPosition();
            
            x = DistanceUnit.METER.toInches(pos.x);
            y = DistanceUnit.METER.toInches(pos.y);
            z = DistanceUnit.METER.toInches(pos.z); 

            aprilRange = Math.hypot(Math.hypot(x,y),z);
            aprilBearing = -bestFiducial.getTargetXDegrees() + Constants.Offset.turretCameraOffset;
            aprilElevation = bestFiducial.getTargetYDegrees() + Constants.Offset.CameraPitch;

            //double realZ = -y * Math.sin(Math.toRadians(Constants.Offset.CameraPitch)) + z * Math.cos(Math.toRadians(Constants.Offset.CameraPitch));
            
            aprilDistance = Math.cos(Math.toRadians(aprilElevation)) * aprilRange;
        
        }
    }
}
