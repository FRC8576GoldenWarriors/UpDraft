package frc.robot.util.skiddetector;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import frc.robot.subsystems.swerve.SwerveConstants;

public class SkidDetector {

  private final SwerveDriveKinematics swerveDriveKinematics;

  public SkidDetector(SwerveDriveKinematics kinematics) {
    swerveDriveKinematics = kinematics;
  }

  public boolean calculate(
      ChassisSpeeds measuredChassisSpeeds, SwerveModuleState[] measuredModuleStates) {
    double minVel = 0.0;
    double maxVel = 0.0;

    measuredChassisSpeeds.vxMetersPerSecond = 0;
    measuredChassisSpeeds.vyMetersPerSecond = 0;

    SwerveModuleState[] rotationOnly =
        swerveDriveKinematics.toSwerveModuleStates(measuredChassisSpeeds);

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
}
