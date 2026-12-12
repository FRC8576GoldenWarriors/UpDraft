package frc.robot.subsystems.vision.apriltag;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.robot.subsystems.vision.VisionIO;
import org.littletonrobotics.junction.AutoLog;

public interface VisionAprilTagIO extends VisionIO {

  public enum ObservationMethod {
    MT1,
    MT2,
    NA
  }

  public enum ObservationRejectionReason {
    REJECT_MT1,
    OBSERVATION_HAS_NO_TAGS,
    POSE_TOO_HIGH,
    POSE_OUT_OF_FIELD,
    TOO_FAR_FROM_CAMERA,
    TOO_CLOSE_TO_CAMERA,
    OBSERVATION_IS_OK
  }

  default void updateInputs(VisionAprilTagIOInputs inputs) {}

  @AutoLog
  class VisionAprilTagIOInputs extends VisionIO.VisionIOInputs {
    public AprilTag[] aprilTagsDetected = new AprilTag[0];
    public PoseObservation[] poseObservations = new PoseObservation[0];
    public StandardDeviation[] standardDeviations = new StandardDeviation[0];
  }

  // NOTE: AdvantageKit cannot serialize WPILib unit Measures (Angle, Distance, Time, ...) inside
  // records. Every record logged through Logger.processInputs/recordOutput must only contain
  // primitives, enums, Strings, WPILib geometry/structs, or other such records. Units are encoded
  // in the field names instead.
  public record AprilTag(
      int id,
      double horizontalAngleDegrees,
      double verticalAngleDegrees,
      double tagAreaPercent,
      double distToCameraMeters,
      double distToRobotMeters,
      double ambiguityPercent) {}

  public record PoseObservation(
      ObservationMethod observationMethod,
      Pose3d megaTagPose3d,
      double megaTagLatencyCompensatedTimestampSeconds,
      double megaTagRawTimestampSeconds,
      double megaTagTotalLatencySeconds,
      int megaTagTotalTagCount,
      double megaTagTagSpan,
      double megaTagAverageTagDistanceFromCameraMeters,
      double megaTagAverageTagAreaPercent) {}

  public record StandardDeviation(
      ObservationMethod observationMethod,
      double xDevMeters,
      double yDevMeters,
      double zDevMeters,
      double rollDevDegrees,
      double pitchDevDegrees,
      double yawDevDegrees,
      double timestampSeconds) {}

  default void setRobotOrientation(
      Angle yaw,
      AngularVelocity yawRate,
      Angle pitch,
      AngularVelocity pitchRate,
      Angle roll,
      AngularVelocity rollRate) {}
}
