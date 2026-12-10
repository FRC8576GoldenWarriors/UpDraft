package frc.robot.util.standarddeviations;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

public class StddevUtil {

  public static Matrix<N3, N1> addStandardDeviations(
      Matrix<N3, N1> firstStddev, Matrix<N3, N1> secondStddev) {
    return VecBuilder.fill(
        Math.sqrt(
            firstStddev.get(1, 0) * firstStddev.get(1, 0)
                + secondStddev.get(1, 0) * secondStddev.get(1, 0)),
        Math.sqrt(
            firstStddev.get(2, 0) * firstStddev.get(2, 0)
                + secondStddev.get(2, 0) * secondStddev.get(2, 0)),
        Math.sqrt(
            firstStddev.get(3, 0) * firstStddev.get(3, 0)
                + secondStddev.get(3, 0) * secondStddev.get(3, 0)));
  }
}
