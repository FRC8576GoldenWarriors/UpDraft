package frc.robot.subsystems.vision.apriltag;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.subsystems.vision.Vision.PoseEstimateConsumer;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.AprilTag;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.ObservationMethod;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.ObservationRejectionReason;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.PoseObservation;
import frc.robot.util.alertmanager.AlertManager;
import frc.robot.util.cameras.CameraConfig;
import frc.robot.util.loggedimpl.LoggedSubsystem;
import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;

public class ApriltagVision extends LoggedSubsystem {

  private final List<Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged>> ioAndInputs;

  private final List<PoseObservation> validPoseObservations;

  public ApriltagVision(PoseEstimateConsumer poseEstimateConsumer, CameraConfig... cameraConfigs) {
    super(VisionConstants.AprilTagVision.LOG_PATH, null, true);

    this.ioAndInputs = new ArrayList<>();
    this.validPoseObservations = new ArrayList<>();

    for (CameraConfig cameraConfig : cameraConfigs) {
      var cameraName = cameraConfig.getLimelightName();
      var io = new VisionAprilTagIOLimelight(cameraName);
      var inputs = new VisionAprilTagIOInputsAutoLogged();

      BooleanSupplier alertConnection = () -> inputs.isConnected;

      AlertManager.getInstance()
          .registerAlert(
              Pair.of(
                  new Alert(cameraName + " limelight is disconnected.", AlertType.kError),
                  alertConnection));

      ioAndInputs.add(Pair.of(io, inputs));
    }
  }

  @Override
  public void periodic() {

    validPoseObservations.clear();

    for (Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged> ioAndInput :
        ioAndInputs) {
      var io = ioAndInput.getFirst();
      var input = ioAndInput.getSecond();

      io.updateInputs(input);
      processInputs(io.getLimelightName(), input);
    }

    List<Pose3d> allTagPoses = new LinkedList<>();
    List<Pose3d> allRobotPoses = new LinkedList<>();
    List<Pose3d> allRobotPosesAccepted = new LinkedList<>();
    List<Pose3d> allRobotPosesRejected = new LinkedList<>();

    for (Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged> ioAndInput :
        ioAndInputs) {

      List<Pose3d> tagPoses = new LinkedList<>();
      List<Pose3d> robotPoses = new LinkedList<>();
      List<Pose3d> robotPosesAccepted = new LinkedList<>();
      List<Pose3d> robotPosesRejected = new LinkedList<>();

      var io = ioAndInput.getFirst();
      var input = ioAndInput.getSecond();

      for (AprilTag tag : input.aprilTagsDetected) {
        var tagPose = VisionConstants.APRIL_TAG_FIELD_LAYOUT.getTagPose(tag.id());
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      for (PoseObservation poseObservation : input.poseObservations) {

        robotPoses.add(poseObservation.megaTagPose3d());

        boolean isObservationValid = rejectionReasonToBoolean(isObservationValid(poseObservation));

        if (isObservationValid) {
          validPoseObservations.add(poseObservation);
          robotPosesAccepted.add(poseObservation.megaTagPose3d());
        } else {
          robotPosesRejected.add(poseObservation.megaTagPose3d());
        }
      }

      record("/" + io.getLimelightName() + "Camera/TagPoses", tagPoses.toArray(Pose3d[]::new));
      record("/" + io.getLimelightName() + "Camera/RobotPoses", robotPoses.toArray(Pose3d[]::new));
      record(
          "/" + io.getLimelightName() + "Camera/AcceptedRobotPoses",
          robotPosesAccepted.toArray(Pose3d[]::new));
      record(
          "/" + io.getLimelightName() + "Camera/RejectedRobotPoses",
          robotPosesRejected.toArray(Pose3d[]::new));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
    }

    record("/Summary/TagPoses", allTagPoses.toArray(Pose3d[]::new));
    record("/Summary/RobotPoses", allRobotPoses.toArray(Pose3d[]::new));
    record("/Summary/AcceptedRobotPoses", allRobotPosesAccepted.toArray(Pose3d[]::new));
    record("/Summary/RejectedRobotPoses", allRobotPosesRejected.toArray(Pose3d[]::new));
  }

  public List<PoseObservation> getValidPoseObservations() {
    return validPoseObservations;
  }

  private ObservationRejectionReason isObservationValid(PoseObservation observation) {

    // Reject megatag 1 poses
    if (observation.observationMethod() == ObservationMethod.MT1)
      return ObservationRejectionReason.REJECT_MT1;

    // No tags visible
    if (observation.megaTagTotalTagCount() < 1)
      return ObservationRejectionReason.OBSERVATION_HAS_NO_TAGS;

    if (observation
        .megaTagAverageTagDistanceFromCamera()
        .gt(VisionConstants.AprilTagVision.MAX_DISTANCE_FROM_CAMERA_TO_TAG))
      return ObservationRejectionReason.TOO_FAR_FROM_CAMERA;

    var robotPose = observation.megaTagPose3d();
    // Pose is too high
    if (robotPose.getZ() > VisionConstants.AprilTagVision.MAX_Z_VALUE_METERS)
      return ObservationRejectionReason.POSE_TOO_HIGH;

    // Outside of the field
    if (robotPose.getX() < 0
        || robotPose.getX() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldLength()
        || robotPose.getY() < 0
        || robotPose.getY() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldWidth())
      return ObservationRejectionReason.POSE_OUT_OF_FIELD;

    return ObservationRejectionReason.OBSERVATION_IS_OK;
  }

  private boolean rejectionReasonToBoolean(ObservationRejectionReason reason) {
    return switch (reason) {
      case REJECT_MT1 -> false;
      case OBSERVATION_HAS_NO_TAGS -> false;
      case POSE_TOO_HIGH -> false;
      case POSE_OUT_OF_FIELD -> false;
      case TOO_FAR_FROM_CAMERA -> false;
      case OBSERVATION_IS_OK -> true;
    };
  }
}
