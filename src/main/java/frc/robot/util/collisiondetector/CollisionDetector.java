package frc.robot.util.collisiondetector;

import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.Time;
import frc.robot.subsystems.swerve.SwerveConstants;

public class CollisionDetector {

  private final LinearFilter xAccelerationFilter;

  private final LinearFilter yAccelerationFilter;

  public CollisionDetector(int samplesToUse, Time timePeriod) {
    xAccelerationFilter =
        LinearFilter.backwardFiniteDifference(1, samplesToUse, timePeriod.in(Seconds));
    yAccelerationFilter =
        LinearFilter.backwardFiniteDifference(1, samplesToUse, timePeriod.in(Seconds));
  }

  public boolean calculate(LinearAcceleration xAcceleration, LinearAcceleration yAcceleration) {
    double xJolt = xAccelerationFilter.calculate(xAcceleration.in(MetersPerSecondPerSecond));
    double yJolt = yAccelerationFilter.calculate(yAcceleration.in(MetersPerSecondPerSecond));
    return Math.sqrt(xJolt * xJolt + yJolt * yJolt) > SwerveConstants.COLLISION_THRESHOLD;
  }

  public Matrix<N3, N1> getStandardDeviations() {
    // TODO: Add standard deviation computation
    return VecBuilder.fill(0, 0, 0);
  }
}
