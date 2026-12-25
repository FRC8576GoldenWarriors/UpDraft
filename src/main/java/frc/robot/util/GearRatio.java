package frc.robot.util;

public class GearRatio {
  private final double ratio;

  public GearRatio() {
    this(1.0);
  }

  private GearRatio(double ratio) {
    this.ratio = ratio;
  }

  public GearRatio withStage(double driving, double driven) {
    if (driving <= 0 || driven <= 0) {
      throw new IllegalArgumentException("Gear stage teeth counts must be positive");
    }
    return new GearRatio(ratio * (driven / driving));
  }

  public double getRatio() {
    return ratio;
  }
}
