package frc.robot.util;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;

public class UnitUtil {

  private UnitUtil() {}

  public static <U extends Unit, M extends Measure<U>> M clamp(M value, M min, M max) {
    if (min.gt(max))
      throw new IllegalArgumentException("Minimum value must be less than the maximum value!");
    if (value.gt(max)) return max;
    if (value.lt(min)) return min;
    return value;
  }

  public static <U extends Unit, M extends Measure<U>> boolean isNear(
      M valueA, M valueB, M tolerance) {
    return valueA.isNear(valueB, tolerance);
  }
}
