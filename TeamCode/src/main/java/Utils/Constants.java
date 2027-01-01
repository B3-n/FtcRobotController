package Utils;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.kinematics.wpilibkinematics.MecanumDriveKinematics;

public class Constants {

    @Config
    public static class Offset {
        public static double turretCameraOffset = 0;
        public static double CameraPitch = 63;
        public static double minimumTurretBearing = 0;
        public static double maximumTurretBearing = 326;
    }

    @Config
    public static class Tuning {
        public static double dFlywheel = 0.3;
        public static double dHood = -2.96;
        public static double hoodZero = 374;
    }

    @Config
    public static class Speeds {
        public static double flyWheelSpeed = 50.0;

        public static double fakeTele = 19.2;

        public static double startSpeed = 80.0;
    }

    @Config
    public static class Turret {
        public static double targetPos = 0.0;

        public static double kP = 0.6;
        public static double kI = 0.0;
        public static double kD = 0.02;
        public static double kS = 0.0;
    }

    @Config
    public static class Flywheel {
        public static double kP = 0.001;
        public static double kI = 0.0;
        public static double kD = 0.0;
    }

    public static MecanumDriveKinematics kinematics = new MecanumDriveKinematics(
            new com.arcrobotics.ftclib.geometry.Translation2d(0, 0),
            new com.arcrobotics.ftclib.geometry.Translation2d(0, 0),
            new com.arcrobotics.ftclib.geometry.Translation2d(0, 0),
            new com.arcrobotics.ftclib.geometry.Translation2d(0, 0)
    );
}
