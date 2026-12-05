package frc.robot.util.collisiondetector;

import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;

import edu.wpi.first.math.filter.LinearFilter;
import edu.wpi.first.units.measure.LinearAcceleration;
import frc.robot.subsystems.swerve.SwerveConstants;

public class CollisionDetector {

  private final LinearFilter xAccelerationFilter;

  private final LinearFilter yAccelerationFilter;

  public CollisionDetector(int samplesToUse, double timePeriod) {
    xAccelerationFilter = LinearFilter.backwardFiniteDifference(1, samplesToUse, timePeriod);
    yAccelerationFilter = LinearFilter.backwardFiniteDifference(1, samplesToUse, timePeriod);
  }

  public boolean calculate(LinearAcceleration xAcceleration, LinearAcceleration yAcceleration) {
    double xJolt = xAccelerationFilter.calculate(xAcceleration.in(MetersPerSecondPerSecond));
    double yJolt = yAccelerationFilter.calculate(yAcceleration.in(MetersPerSecondPerSecond));
    return Math.sqrt(xJolt * xJolt + yJolt * yJolt) > SwerveConstants.COLLISION_THRESHOLD;
  }
}
