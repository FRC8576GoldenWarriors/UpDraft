package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;

public class VisionConstants {
  public static final String LOG_PATH = "Vision/";

  public static final AprilTagFieldLayout APRIL_TAG_FIELD_LAYOUT =
      AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

  public static class AprilTagVision {

    public static final String LOG_PATH = "Vision/AprilTag/";

    public static final double MAX_Z_VALUE_METERS = 1;

    public static final Distance MIN_DISTANCE_FROM_CAMERA_TO_TAG = Meters.of(0.25);
    public static final Distance MAX_DISTANCE_FROM_CAMERA_TO_TAG = Meters.of(3);

    public static final Distance MIN_XY_STDDEVS = Meters.of(0.001);
    public static final Distance MAX_XY_STDDEVS = Meters.of(3);
    public static final Distance BASE_XY_STDDEVS = Meters.of(0.01);
    public static final Angle BASE_THETA_STDDEVS = Degrees.of(999999);
    public static final double DISTANCE_EXPONENT = 2;
    public static final double TAG_COUNT_EXPONENT = 0.5;
  }

  public static class ObjectVision {

    public static final String LOG_PATH = "Vision/ObjectDetection/";

    public static final Distance ALGAE_HALF_HEIGHT = Meters.of(0.4064).div(2);
    public static final Distance CORAL_HALF_HEIGHT = Meters.of(0.1143).div(2);

    public static final Distance MIN_DISTANCE_FROM_CAMERA_TO_OBJECT = Meters.zero();
    public static final Distance MAX_DISTANCE_FROM_CAMERA_TO_OBJECT = Meters.of(2);
  }
}
