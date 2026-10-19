package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.units.measure.Distance;

public class VisionConstants {
  public static final String LOG_PATH = "Vision/";

  public static final AprilTagFieldLayout APRIL_TAG_FIELD_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

  public static class AprilTagVision {

    public static final String LOG_PATH = VisionConstants.LOG_PATH + "AprilTag/";

    public static final double MAX_Z_VALUE_METERS = 1;

    public static final Distance MIN_DISTANCE_FROM_CAMERA_TO_TAG = Meters.of(0.25);
    public static final Distance MAX_DISTANCE_FROM_CAMERA_TO_TAG = Meters.of(3);
  }

  public static class ObjectVision {

    public static final String LOG_PATH = VisionConstants.LOG_PATH + "ObjectDetection/";
  }
}
