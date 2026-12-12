package frc.robot.subsystems.vision.object;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.Radians;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.object.VisionObjectIO.GamePiece;
import frc.robot.subsystems.vision.object.VisionObjectIO.ObjectDetection;
import frc.robot.subsystems.vision.object.VisionObjectIO.ObjectPoseEstimation;
import frc.robot.util.GlobalRobotState;
import frc.robot.util.alertmanager.AlertManager;
import frc.robot.util.cameras.CameraConfig;
import frc.robot.util.loggedimpl.LoggedSubsystem;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;

public class ObjectVision extends LoggedSubsystem {

  private final List<Pair<VisionObjectIOLimelight, VisionObjectIOInputsAutoLogged>> ioAndInputs;

  private final GlobalRobotState globalRobotState;

  private final List<ObjectPoseEstimation> objectPoses;
  private final List<ObjectPoseEstimation> validObjectPoses;
  private final List<ObjectPoseEstimation> rejectedObjectPoses;
  private final List<VisionObjectIO.ObservationRejectionReason> rejectedObjectPosesReasons;

  private final List<ObjectPoseEstimation> allObjectPoses;
  private final List<ObjectPoseEstimation> allValidObjectPoses;
  private final List<ObjectPoseEstimation> allRejectedObjectPoses;
  private final List<VisionObjectIO.ObservationRejectionReason> allRejectedObjectPosesReasons;

  public ObjectVision(CameraConfig... cameraConfigs) {
    super(VisionConstants.ObjectVision.LOG_PATH, null, true);

    this.ioAndInputs = new ArrayList<>();

    this.objectPoses = new ArrayList<>();
    this.validObjectPoses = new ArrayList<>();
    this.rejectedObjectPoses = new ArrayList<>();
    this.rejectedObjectPosesReasons = new ArrayList<>();

    this.allObjectPoses = new ArrayList<>();
    this.allValidObjectPoses = new ArrayList<>();
    this.allRejectedObjectPoses = new ArrayList<>();
    this.allRejectedObjectPosesReasons = new ArrayList<>();

    globalRobotState = GlobalRobotState.getInstance();

    for (CameraConfig cameraConfig : cameraConfigs) {
      var cameraName = cameraConfig.getLimelightName();

      var io = new VisionObjectIOLimelight(cameraName);
      var inputs = new VisionObjectIOInputsAutoLogged();

      io.setCameraPoseInRobotSpace(cameraConfig.getLimelightPose());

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
    allObjectPoses.clear();
    allValidObjectPoses.clear();
    allRejectedObjectPoses.clear();
    allRejectedObjectPosesReasons.clear();

    for (Pair<VisionObjectIOLimelight, VisionObjectIOInputsAutoLogged> ioAndInput : ioAndInputs) {
      var io = ioAndInput.getFirst();
      var input = ioAndInput.getSecond();

      io.updateInputs(input);
      processInputs(io.getLimelightName(), input);

      objectPoses.clear();
      validObjectPoses.clear();
      rejectedObjectPoses.clear();
      rejectedObjectPosesReasons.clear();

      Pose2d robotPoseAtCapture =
          globalRobotState
              .getPoseAtTime(
                  Seconds.of(Timer.getTimestamp())
                      .minus(input.captureLatency)
                      .minus(input.pipelineLatency))
              .orElse(Pose2d.kZero);

      for (ObjectDetection objectDetection : input.objectDetections) {

        Optional<Translation2d> maybeObjectTranslation =
            calculateFieldRelativeObjectTranslation(
                objectDetection.gamePiece(),
                io.getCameraPoseInRobotSpace(),
                robotPoseAtCapture,
                Degrees.of(objectDetection.horizontalAngleDegrees()),
                Degrees.of(objectDetection.verticalAngleDegrees()));

        // The ray never intersects the ground plane (or the detection is behind the camera), so
        // there is no usable pose. Skip it instead of fabricating a pose at the field origin.
        if (maybeObjectTranslation.isEmpty()) continue;

        Translation2d objectTranslation = maybeObjectTranslation.get();

        ObjectPoseEstimation objectPoseEstimation =
            new ObjectPoseEstimation(
                objectDetection.gamePiece(),
                objectTranslation,
                objectTranslation.getDistance(robotPoseAtCapture.getTranslation()),
                objectTranslation
                    .minus(robotPoseAtCapture.getTranslation())
                    .getAngle()
                    .minus(robotPoseAtCapture.getRotation())
                    .getRadians());

        VisionObjectIO.ObservationRejectionReason validObservation =
            isObservationValid(objectPoseEstimation);

        objectPoses.add(objectPoseEstimation);
        if (validObservation == VisionObjectIO.ObservationRejectionReason.OBSERVATION_IS_OK) {
          validObjectPoses.add(objectPoseEstimation);
        } else {
          rejectedObjectPoses.add(objectPoseEstimation);
          rejectedObjectPosesReasons.add(validObservation);
        }
      }

      // Log once per camera per loop (not once per detection).
      record(
          "/" + io.getLimelightName() + "Camera/ObjectPoses",
          objectPoses.toArray(ObjectPoseEstimation[]::new));
      record(
          "/" + io.getLimelightName() + "Camera/ValidObjectPoses",
          validObjectPoses.toArray(ObjectPoseEstimation[]::new));
      record(
          "/" + io.getLimelightName() + "Camera/RejectedObjectPoses",
          rejectedObjectPoses.toArray(ObjectPoseEstimation[]::new));
      record(
          "/" + io.getLimelightName() + "Camera/RejectedObjectPosesReasons",
          rejectedObjectPosesReasons.toArray(VisionObjectIO.ObservationRejectionReason[]::new));

      allObjectPoses.addAll(objectPoses);
      allValidObjectPoses.addAll(validObjectPoses);
      allRejectedObjectPoses.addAll(rejectedObjectPoses);
      allRejectedObjectPosesReasons.addAll(rejectedObjectPosesReasons);
    }

    record("/Summary/AllObjectPoses", allObjectPoses.toArray(ObjectPoseEstimation[]::new));
    record(
        "/Summary/AllValidObjectPoses", allValidObjectPoses.toArray(ObjectPoseEstimation[]::new));
    record(
        "/Summary/AllRejectedObjectPoses",
        allRejectedObjectPoses.toArray(ObjectPoseEstimation[]::new));
    record(
        "/Summary/AllRejectedObjectPosesReasons",
        allRejectedObjectPosesReasons.toArray(VisionObjectIO.ObservationRejectionReason[]::new));
  }

  private static Optional<Translation2d> calculateFieldRelativeObjectTranslation(
      GamePiece gamePiece,
      Pose3d robotToCameraPose,
      Pose2d robotPoseAtCapture,
      Angle txnc,
      Angle tync) {
    Distance gamePieceHeight =
        (gamePiece == GamePiece.CORAL)
            ? VisionConstants.ObjectVision.CORAL_HALF_HEIGHT
            : VisionConstants.ObjectVision.ALGAE_HALF_HEIGHT;

    Transform3d robotToCameraTransform3d = robotToCameraPose.minus(Pose3d.kZero);

    double xNorm = Math.tan(txnc.in(Radians));
    double yNorm = Math.tan(tync.in(Radians));

    Translation3d rayCam = new Translation3d(1.0, -xNorm, yNorm);

    Translation3d rayRobot = rayCam.rotateBy(robotToCameraTransform3d.getRotation());
    Translation3d cameraPose = robotToCameraTransform3d.getTranslation();

    if (Math.abs(rayRobot.getZ()) < 1e-6) return Optional.empty();

    double t = (gamePieceHeight.in(Meters) - cameraPose.getZ()) / rayRobot.getZ();

    if (t <= 0.0) return Optional.empty();

    Translation2d robotRelativeObjectTranslation2d =
        new Translation2d(
            cameraPose.getX() + t * rayRobot.getX(), cameraPose.getY() + t * rayRobot.getY());

    return Optional.of(
        robotPoseAtCapture
            .getTranslation()
            .plus(robotRelativeObjectTranslation2d.rotateBy(robotPoseAtCapture.getRotation())));
  }

  private static VisionObjectIO.ObservationRejectionReason isObservationValid(
      ObjectPoseEstimation poseEstimation) {
    if (poseEstimation.objectDistanceMeters()
        < VisionConstants.ObjectVision.MIN_DISTANCE_FROM_CAMERA_TO_OBJECT.in(Meters))
      return VisionObjectIO.ObservationRejectionReason.TOO_CLOSE_TO_CAMERA;

    if (poseEstimation.objectDistanceMeters()
        > VisionConstants.ObjectVision.MAX_DISTANCE_FROM_CAMERA_TO_OBJECT.in(Meters))
      return VisionObjectIO.ObservationRejectionReason.TOO_FAR_FROM_CAMERA;

    Translation2d objectTranslation = poseEstimation.fieldRelativeObjectTranslation();

    if (objectTranslation.getX() < 0
        || objectTranslation.getX() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldLength()
        || objectTranslation.getY() < 0
        || objectTranslation.getY() > VisionConstants.APRIL_TAG_FIELD_LAYOUT.getFieldWidth())
      return VisionObjectIO.ObservationRejectionReason.POSE_OUT_OF_FIELD;

    return VisionObjectIO.ObservationRejectionReason.OBSERVATION_IS_OK;
  }

  public void setThrottle(int throttle) {
    for (Pair<VisionObjectIOLimelight, VisionObjectIOInputsAutoLogged> ioAndInput : ioAndInputs) {
      var io = ioAndInput.getFirst();
      io.setThrottle(throttle);
    }
  }
}
