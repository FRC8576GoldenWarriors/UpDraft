package frc.robot.util;

import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;

public final class UnitUtil {
  private UnitUtil() {}

  public static <U extends Unit, M extends Measure<U>> M clamp(M value, M min, M max) {
    if (value.lt(min)) return min;
    if (value.gt(max)) return max;
    return value;
  }
}
