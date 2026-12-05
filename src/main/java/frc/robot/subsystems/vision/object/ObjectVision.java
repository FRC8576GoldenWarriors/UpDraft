package frc.robot.subsystems.vision.object;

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

  private final List<ObjectPoseEstimation> validObjectPoses;

  public ObjectVision(CameraConfig... cameraConfigs) {
    super(VisionConstants.ObjectVision.LOG_PATH, null, true);

    this.ioAndInputs = new ArrayList<>();
    this.validObjectPoses = new ArrayList<>();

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
    validObjectPoses.clear();

    List<ObjectPoseEstimation> allObjectPoses = new ArrayList<>();

    for (Pair<VisionObjectIOLimelight, VisionObjectIOInputsAutoLogged> ioAndInput : ioAndInputs) {
      var io = ioAndInput.getFirst();
      var input = ioAndInput.getSecond();

      io.updateInputs(input);
      processInputs(io.getLimelightName(), input);

      List<ObjectPoseEstimation> objectPoses = new ArrayList<>();
      Pose2d robotPoseAtCapture =
          globalRobotState
              .getPoseAtTime(
                  Seconds.of(Timer.getFPGATimestamp())
                      .minus(input.captureLatency)
                      .minus(input.pipelineLatency))
              .orElse(Pose2d.kZero);

      for (ObjectDetection objectDetection : input.objectDetections) {

        Translation2d objectTranslation =
            calculateFieldRelativeObjectTranslation(
                    objectDetection.gamePiece(),
                    io.getCameraPoseInRobotSpace(),
                    robotPoseAtCapture,
                    objectDetection.horizontalAngle(),
                    objectDetection.verticalAngle())
                .orElse(Translation2d.kZero);

        if (objectTranslation.equals(Translation2d.kZero)) continue;

        objectPoses.add(
            new ObjectPoseEstimation(
                objectDetection.gamePiece(),
                objectTranslation,
                Meters.of(objectTranslation.getDistance(robotPoseAtCapture.getTranslation())),
                objectTranslation
                    .minus(robotPoseAtCapture.getTranslation())
                    .getAngle()
                    .minus(robotPoseAtCapture.getRotation())
                    .getMeasure()));

        record(
            "/" + io.getLimelightName() + "Camera/ObjectPoses",
            objectPoses.toArray(ObjectPoseEstimation[]::new));
      }

      allObjectPoses.addAll(objectPoses);

      record("/Summary/AllObjectPoses", allObjectPoses.toArray(ObjectPoseEstimation[]::new));
    }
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
}
