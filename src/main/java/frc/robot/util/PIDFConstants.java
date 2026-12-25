package frc.robot.util;

import com.ctre.phoenix6.configs.Slot0Configs;

public record PIDFConstants(
    double kP, double kI, double kD, double kS, double kG, double kV, double kA) {

  public static Slot0Configs toSlot0Configs(PIDFConstants constants) {
    return new Slot0Configs()
        .withKP(constants.kP)
        .withKI(constants.kI)
        .withKD(constants.kD)
        .withKS(constants.kS)
        .withKG(constants.kG)
        .withKV(constants.kV)
        .withKA(constants.kA);
  }

  public double[] toArray() {
    return new double[] {kP, kI, kD, kS, kG, kV, kA};
  }
}
