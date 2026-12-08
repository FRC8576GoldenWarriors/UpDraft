package frc.robot.util;

import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Time;
import frc.robot.subsystems.swerve.SwerveConstants;
import frc.robot.subsystems.vision.apriltag.VisionAprilTagIO.AprilTag;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Function;

public class GlobalRobotState {

  private static GlobalRobotState robotState = null;

  private Function<Double, Optional<Pose2d>> poseAtTimeFunction = null;

  private final List<AprilTag> acceptedAprilTagObservations = new ArrayList<>();

  private Pose2d robotPose = Pose2d.kZero;

  private ChassisSpeeds robotChassisSpeeds = SwerveConstants.ZERO_ROBOT_CHASSIS_SPEEDS;

  private GlobalRobotState() {}

  public static GlobalRobotState getInstance() {
    if (robotState == null) {
      return robotState = new GlobalRobotState();
    }
    return robotState;
  }

  public GlobalRobotState withPoseAtTimeFunction(
      Function<Double, Optional<Pose2d>> poseAtTimeFunction) {
    this.poseAtTimeFunction = poseAtTimeFunction;
    return this;
  }

  public void accept(SwerveDriveState swerveDriveState) {
    robotPose = swerveDriveState.Pose;
    robotChassisSpeeds = swerveDriveState.Speeds;
  }

  public void accept(List<AprilTag> allDetectedAprilTags) {
    acceptedAprilTagObservations.clear();
    acceptedAprilTagObservations.addAll(allDetectedAprilTags);
  }

  public Optional<Pose2d> getPoseAtTime(Time time) {
    if (poseAtTimeFunction == null) {
      return Optional.empty();
    }
    return poseAtTimeFunction.apply(Utils.fpgaToCurrentTime(time.in(Seconds)));
  }

  public Pose2d getPose() {
    return robotPose;
  }

  public ChassisSpeeds getChassisSpeeds() {
    return robotChassisSpeeds;
  }
}
