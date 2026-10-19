package frc.robot.subsystems.vision;

import frc.robot.subsystems.vision.apriltag.ApriltagVision;
import frc.robot.subsystems.vision.object.ObjectVision;
import frc.robot.util.cameras.CameraConfig;
import frc.robot.util.cameras.CameraConfig.CameraType;
import java.util.ArrayList;
import java.util.List;

public class Vision {

  private final CameraConfig[] configs;

  private final List<CameraConfig> apriltagCameraConfigs = new ArrayList<>();
  private final List<CameraConfig> objectCameraConfigs = new ArrayList<>();

  private final ApriltagVision apriltagVision;
  private final ObjectVision objectVision;

  public Vision(CameraConfig... cameraConfigs) {
    this.configs = cameraConfigs;

    for (CameraConfig config : cameraConfigs) {
      if (config.getCameraType() == CameraType.TAG) apriltagCameraConfigs.add(config);
      if (config.getCameraType() == CameraType.OBJECT) objectCameraConfigs.add(config);
    }

    apriltagVision = new ApriltagVision(apriltagCameraConfigs.toArray(CameraConfig[]::new));
    objectVision = new ObjectVision(objectCameraConfigs.toArray(CameraConfig[]::new));
  }
}
