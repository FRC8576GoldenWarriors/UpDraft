package frc.robot.util.cameras;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.util.cameras.CameraConfig.CameraType;

public class CameraConstants {
  public static final CameraConfig OBJECT_LIMELIGHT =
      new CameraConfig("objcam")
          .withCameraType(CameraType.OBJECT)
          .withLimelightPose(
              new Pose3d(
                  new Translation3d(Inches.of(2.109), Inches.of(1.212e-5), Inches.of(32.361)),
                  new Rotation3d(Degrees.zero(), Degrees.of(60), Degrees.zero())));
  public static final CameraConfig BACK_LEFT_TAG_LIMELIGHT =
      new CameraConfig("bltag")
          .withCameraType(CameraType.TAG)
          .withLimelightPose(
              new Pose3d(
                  new Translation3d(Inches.of(12.558), Inches.of(10.946), Inches.of(12.324)),
                  new Rotation3d(Degrees.zero(), Degrees.of(2.65), Degrees.of(275))));

  public static final CameraConfig BACK_RIGHT_TAG_LIMELIGHT =
      new CameraConfig("brtag")
          .withCameraType(CameraType.TAG)
          .withLimelightPose(
              new Pose3d(
                  new Translation3d(Inches.of(-12.558), Inches.of(10.946), Inches.of(12.316)),
                  new Rotation3d(Degrees.zero(), Degrees.of(2.65), Degrees.of(265))));
}
