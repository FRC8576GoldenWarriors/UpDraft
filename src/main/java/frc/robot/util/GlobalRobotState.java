package frc.robot.util;

import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.measure.Time;
import java.util.Optional;
import java.util.function.Function;

public class GlobalRobotState {

  private static GlobalRobotState robotState = null;
  private Function<Double, Optional<Pose2d>> poseAtTimeFunction = null;

  private GlobalRobotState() {}

  public static GlobalRobotState getInstance() {
    if (robotState == null) {
      return robotState = new GlobalRobotState();
    }
    return robotState;
  }

  public void withPoseAtTimeFunction(Function<Double, Optional<Pose2d>> poseAtTimeFunction) {
    this.poseAtTimeFunction = poseAtTimeFunction;
  }

  public Optional<Pose2d> getPoseAtTime(Time time) {
    if (poseAtTimeFunction == null) {
      return Optional.empty();
    }
    return poseAtTimeFunction.apply(Utils.fpgaToCurrentTime(time.in(Seconds)));
  }
}
