package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Time;
import frc.robot.subsystems.vision.apriltag.ApriltagVision;
import frc.robot.subsystems.vision.object.ObjectVision;
import frc.robot.util.cameras.CameraConfig;
import frc.robot.util.cameras.CameraConfig.CameraType;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BiConsumer;

public class Vision {

  private final CameraConfig[] configs;

  private final List<CameraConfig> apriltagCameraConfigs = new ArrayList<>();
  private final List<CameraConfig> objectCameraConfigs = new ArrayList<>();

  private final ApriltagVision apriltagVision;
  private final ObjectVision objectVision;

  public Vision(BiConsumer<Pose2d, Time> poseEstimateConsumer, CameraConfig... cameraConfigs) {
    this.configs = cameraConfigs;

    for (CameraConfig config : cameraConfigs) {
      if (config.getCameraType() == CameraType.TAG) apriltagCameraConfigs.add(config);
      if (config.getCameraType() == CameraType.OBJECT) objectCameraConfigs.add(config);
    }

    apriltagVision =
        new ApriltagVision(
            poseEstimateConsumer, apriltagCameraConfigs.toArray(CameraConfig[]::new));
    objectVision = new ObjectVision(objectCameraConfigs.toArray(CameraConfig[]::new));
  }

  public void setThrottle(int throttle) {
    apriltagVision.setThrottle(throttle);
    objectVision.setThrottle(throttle);
  }
}
