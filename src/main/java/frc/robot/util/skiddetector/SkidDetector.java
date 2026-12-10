package frc.robot.util.skiddetector;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.subsystems.swerve.SwerveConstants;

public class SkidDetector {

  private final SwerveDriveKinematics swerveDriveKinematics;

  private double maxVel = 0.0;
  private double minVel = Double.POSITIVE_INFINITY;
  private double prevTimeSecs = 0.0;

  public SkidDetector(SwerveDriveKinematics kinematics) {
    swerveDriveKinematics = kinematics;
  }

  public boolean calculate(
      ChassisSpeeds measuredChassisSpeeds, SwerveModuleState[] measuredModuleStates) {

    ChassisSpeeds rotationChassisSpeeds =
        new ChassisSpeeds(0, 0, measuredChassisSpeeds.omegaRadiansPerSecond);

    SwerveModuleState[] rotationOnly =
        swerveDriveKinematics.toSwerveModuleStates(rotationChassisSpeeds);

    for (int i = 0; i < rotationOnly.length; i++) {
      double measuredVelocity = measuredModuleStates[i].speedMetersPerSecond;
      Rotation2d measuredRotation = measuredModuleStates[i].angle;

      double rotationalVelocity = rotationOnly[i].speedMetersPerSecond;
      Rotation2d rotationalRotation = rotationOnly[i].angle;

      double vX =
          (measuredVelocity * measuredRotation.getCos())
              - (rotationalVelocity * rotationalRotation.getCos());
      double vY =
          (measuredVelocity * measuredRotation.getSin())
              - (rotationalVelocity * rotationalRotation.getSin());

      double skidVelocity = Math.sqrt(vX * vX + vY * vY);

      minVel = Math.min(minVel, skidVelocity);
      maxVel = Math.max(maxVel, skidVelocity);
    }

    if (minVel < SwerveConstants.MIN_VELOCITY_THRESHOLD
        && maxVel < SwerveConstants.MIN_VELOCITY_THRESHOLD) {
      return false;
    }

    return (maxVel / minVel) > SwerveConstants.SKID_THRESHOLD;
  }

  public Matrix<N3, N1> getStandardDeviations(SwerveModuleState[] targetModuleStates) {

    ChassisSpeeds targetChassisSpeeds = swerveDriveKinematics.toChassisSpeeds(targetModuleStates);
    ChassisSpeeds targetTranslationalSpeeds =
        new ChassisSpeeds(
            targetChassisSpeeds.vxMetersPerSecond, targetChassisSpeeds.vyMetersPerSecond, 0.0);
    SwerveModuleState targetTranslationalSwerveModuleState =
        swerveDriveKinematics.toSwerveModuleStates(targetTranslationalSpeeds)[0];

    double deviation =
        Math.max(
            Math.abs(targetTranslationalSwerveModuleState.speedMetersPerSecond - minVel),
            Math.abs(targetTranslationalSwerveModuleState.speedMetersPerSecond - maxVel));

    double currentTime = Timer.getTimestamp();

    deviation = deviation * (currentTime - prevTimeSecs);

    prevTimeSecs = currentTime;

    return VecBuilder.fill(
        deviation, deviation, SwerveConstants.DRIVETRAIN_BASE_STANDARD_DEVIATIONS.get(3, 1));
  }
}
