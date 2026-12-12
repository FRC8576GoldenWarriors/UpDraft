package frc.robot.subsystems.vision.apriltag;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.subsystems.swerve.SwerveIO;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.AprilTag;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.ObservationMethod;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.PoseObservation;
import frc.robot.util.GlobalRobotState;
import frc.robot.util.alertmanager.AlertManager;
import frc.robot.util.cameras.CameraConfig;
import frc.robot.util.loggedimpl.LoggedSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

public class ApriltagVision extends LoggedSubsystem {

  private final List<Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged>> ioAndInputs;

  private final SwerveIO.PoseEstimateConsumer<Pose2d, Time, Matrix<N3, N1>> poseEstimateConsumer;

  private final List<PoseObservation> validPoseObservations;

  private final List<AprilTag> allAprilTags;
  private final List<Pose3d> allTagPoses;
  private final List<Pose3d> allRobotPoses;
  private final List<Pose3d> allRobotPosesAccepted;
  private final List<Pose3d> allRobotPosesRejected;
  private final List<VisionAprilTagIO.ObservationRejectionReason> allRobotPoseRejectionReasons;

  private final List<Pose3d> tagPoses;
  private final List<Pose3d> robotPoses;
  private final List<Pose3d> robotPosesAccepted;
  private final List<Pose3d> robotPosesRejected;
  private final List<VisionAprilTagIO.ObservationRejectionReason> robotPoseRejectionReasons;

  public ApriltagVision(
      SwerveIO.PoseEstimateConsumer<Pose2d, Time, Matrix<N3, N1>> poseEstimateConsumer,
      CameraConfig... cameraConfigs) {
    super(VisionConstants.AprilTagVision.LOG_PATH, null, true);

    this.poseEstimateConsumer = poseEstimateConsumer;

    this.ioAndInputs = new ArrayList<>();
    this.validPoseObservations = new ArrayList<>();

    this.allAprilTags = new ArrayList<>();
    this.allTagPoses = new ArrayList<>();
    this.allRobotPoses = new ArrayList<>();
    this.allRobotPosesAccepted = new ArrayList<>();
    this.allRobotPosesRejected = new ArrayList<>();
    this.allRobotPoseRejectionReasons = new ArrayList<>();

    this.tagPoses = new ArrayList<>();
    this.robotPoses = new ArrayList<>();
    this.robotPosesAccepted = new ArrayList<>();
    this.robotPosesRejected = new ArrayList<>();
    this.robotPoseRejectionReasons = new ArrayList<>();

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

    allAprilTags.clear();
    allTagPoses.clear();
    allRobotPoses.clear();
    allRobotPosesAccepted.clear();
    allRobotPosesRejected.clear();
    allRobotPoseRejectionReasons.clear();

    for (Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged> ioAndInput :
        ioAndInputs) {
      var io = ioAndInput.getFirst();
      var input = ioAndInput.getSecond();

      io.updateInputs(input);
      processInputs(io.getLimelightName(), input);

      tagPoses.clear();
      robotPoses.clear();
      robotPosesAccepted.clear();
      robotPosesRejected.clear();
      robotPoseRejectionReasons.clear();

      for (AprilTag tag : input.aprilTagsDetected) {
        allAprilTags.add(tag);
        var tagPose = VisionConstants.APRIL_TAG_FIELD_LAYOUT.getTagPose(tag.id());
        if (tagPose.isPresent()) {
          tagPoses.add(tagPose.get());
        }
      }

      for (PoseObservation poseObservation : input.poseObservations) {

        robotPoses.add(poseObservation.megaTagPose3d());

        VisionAprilTagIO.ObservationRejectionReason observationRejectionReason =
            isObservationValid(poseObservation);

        if (observationRejectionReason
            == VisionAprilTagIO.ObservationRejectionReason.OBSERVATION_IS_OK) {
          validPoseObservations.add(poseObservation);
          robotPosesAccepted.add(poseObservation.megaTagPose3d());

          double stddevXY = VisionConstants.AprilTagVision.BASE_XY_STDDEVS.in(Meters);

          stddevXY =
              MathUtil.clamp(
                  stddevXY
                      * Math.pow(
                          poseObservation.megaTagAverageTagDistanceFromCameraMeters(),
                          VisionConstants.AprilTagVision.DISTANCE_EXPONENT)
                      / Math.pow(
                          poseObservation.megaTagTotalTagCount(),
                          VisionConstants.AprilTagVision.TAG_COUNT_EXPONENT),
                  VisionConstants.AprilTagVision.MIN_XY_STDDEVS.in(Meters),
                  VisionConstants.AprilTagVision.MAX_XY_STDDEVS.in(Meters));

          double stddevTheta = VisionConstants.AprilTagVision.BASE_THETA_STDDEVS.in(Degrees);

          poseEstimateConsumer.accept(
              poseObservation.megaTagPose3d().toPose2d(),
              Seconds.of(poseObservation.megaTagLatencyCompensatedTimestampSeconds()),
              VecBuilder.fill(stddevXY, stddevXY, stddevTheta));
        } else {
          robotPosesRejected.add(poseObservation.megaTagPose3d());
          robotPoseRejectionReasons.add(observationRejectionReason);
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
      record(
          "/" + io.getLimelightName() + "Camera/RejectedRobotPosesReasons",
          robotPoseRejectionReasons.toArray(VisionAprilTagIO.ObservationRejectionReason[]::new));

      allTagPoses.addAll(tagPoses);
      allRobotPoses.addAll(robotPoses);
      allRobotPosesAccepted.addAll(robotPosesAccepted);
      allRobotPosesRejected.addAll(robotPosesRejected);
      allRobotPoseRejectionReasons.addAll(robotPoseRejectionReasons);
    }

    GlobalRobotState.getInstance().accept(allAprilTags);

    record("/Summary/TagPoses", allTagPoses.toArray(Pose3d[]::new));
    record("/Summary/RobotPoses", allRobotPoses.toArray(Pose3d[]::new));
    record("/Summary/AcceptedRobotPoses", allRobotPosesAccepted.toArray(Pose3d[]::new));
    record("/Summary/RejectedRobotPoses", allRobotPosesRejected.toArray(Pose3d[]::new));
    record(
        "/Summary/RejectedRobotPosesReasons",
        allRobotPoseRejectionReasons.toArray(VisionAprilTagIO.ObservationRejectionReason[]::new));
  }

  public List<PoseObservation> getValidPoseObservations() {
    return validPoseObservations;
  }

  private VisionAprilTagIO.ObservationRejectionReason isObservationValid(
      PoseObservation observation) {

    // Reject megatag 1 poses
    if (observation.observationMethod() == ObservationMethod.MT1)
      return VisionAprilTagIO.ObservationRejectionReason.REJECT_MT1;

    // No tags visible
    if (observation.megaTagTotalTagCount() < 1)
      return VisionAprilTagIO.ObservationRejectionReason.OBSERVATION_HAS_NO_TAGS;

    if (observation.megaTagAverageTagDistanceFromCameraMeters()
        > VisionConstants.AprilTagVision.MAX_DISTANCE_FROM_CAMERA_TO_TAG.in(Meters))
      return VisionAprilTagIO.ObservationRejectionReason.TOO_FAR_FROM_CAMERA;

    if (observation.megaTagAverageTagDistanceFromCameraMeters()
        < VisionConstants.AprilTagVision.MIN_DISTANCE_FROM_CAMERA_TO_TAG.in(Meters))
      return VisionAprilTagIO.ObservationRejectionReason.TOO_CLOSE_TO_CAMERA;

    var robotPose = observation.megaTagPose3d();
    // Pose is too high
    if (robotPose.getZ() > VisionConstants.AprilTagVision.MAX_Z_VALUE_METERS)
      return VisionAprilTagIO.ObservationRejectionReason.POSE_TOO_HIGH;

    // Outside of the field
    if (robotPose.getX() < 0
        || robotPose.getX() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldLength()
        || robotPose.getY() < 0
        || robotPose.getY() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldWidth())
      return VisionAprilTagIO.ObservationRejectionReason.POSE_OUT_OF_FIELD;

    return VisionAprilTagIO.ObservationRejectionReason.OBSERVATION_IS_OK;
  }

  public void setThrottle(int throttle) {
    for (Pair<VisionAprilTagIOLimelight, VisionAprilTagIOInputsAutoLogged> ioAndInput :
        ioAndInputs) {
      var io = ioAndInput.getFirst();
      io.setThrottle(throttle);
    }
  }
}
