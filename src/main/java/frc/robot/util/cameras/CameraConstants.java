package frc.robot.util.cameras;

import edu.wpi.first.math.geometry.Pose3d;
import frc.robot.util.cameras.CameraConfig.CameraType;

public class CameraConstants {
  public static CameraConfig backLeftLimelight =
      new CameraConfig("BackLeftApriltag")
          .withCameraType(CameraType.TAG)
          .withLimelightPose(Pose3d.kZero);
}
