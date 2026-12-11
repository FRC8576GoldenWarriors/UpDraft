// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.orca;

import static edu.wpi.first.units.Units.MetersPerSecond;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveConstants;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;

public class Orca extends SubsystemBase {
  /** Creates a new Orca. */
  private final RobotContainer robotContainer;

  private final Swerve swerve;

  private Pose2d currentRobotPose = new Pose2d();

  private ChassisSpeeds currentChassisSpeeds = SwerveConstants.ZERO_ROBOT_CHASSIS_SPEEDS;
  private LinearVelocity chassisSpeedMagnitude = MetersPerSecond.zero();

  public enum WantedState {
    // Swerve States
    DEFAULT_STATE,
    TELEOP,
    ROTATION_LOCK,
    WHEEL_LOCK_WITH_X,
    IDLE,
    TAXI,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,
    ODOMETRY_TEST;
  }

  private enum SystemState {
    // Swerve States
    DEFAULT_STATE,
    TELEOP,
    ROTATION_LOCK,
    WHEEL_LOCK_WITH_X,
    IDLE,
    TAXI,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,
    ODOMETRY_TEST;
  }

  private WantedState wantedState = WantedState.IDLE;

  private SystemState systemState = SystemState.IDLE;

  public Orca(RobotContainer robotContainer) {
    this.robotContainer = robotContainer;
    this.swerve = robotContainer.getSwerveSubsystem();
  }

  public void setWantedState(WantedState state) {
    this.wantedState = state;
  }

  public Command commandWantedState(WantedState state) {
    return Commands.runOnce(() -> setWantedState(state)).withName(state.toString());
  }

  public Command commandWantedState(WantedState state, String commandName) {
    return Commands.runOnce(() -> setWantedState(state)).withName(commandName);
  }

  public WantedState getWantedState() {
    return this.wantedState;
  }

  public boolean stateEquals(WantedState state) {
    return getWantedState() == state;
  }

  public boolean stateEqualsAny(WantedState... states) {
    return Arrays.stream(states).anyMatch(this::stateEquals);
  }

  @Override
  public void periodic() {

    // ! Add a method to track robot state. Should include pose, chassisSpeed, and other important
    // state data.

    systemState = handleStateTransitions();

    Logger.recordOutput(OrcaConstants.LOG_PATH + "WantedState", wantedState);
    Logger.recordOutput(OrcaConstants.LOG_PATH + "CurrentState", systemState);

    applyStates();
  }

  private SystemState handleStateTransitions() {
    return switch (wantedState) {
      case TELEOP -> SystemState.TELEOP;
      case ROTATION_LOCK -> SystemState.ROTATION_LOCK;
      case WHEEL_LOCK_WITH_X -> SystemState.WHEEL_LOCK_WITH_X;
      case IDLE -> SystemState.IDLE;
      case TAXI -> SystemState.TAXI;
      case SYS_ID_TRANSLATION -> SystemState.SYS_ID_TRANSLATION;
      case SYS_ID_STEER -> SystemState.SYS_ID_STEER;
      case SYS_ID_ROTATION -> SystemState.SYS_ID_ROTATION;
      case WHEEL_RADIUS_CHARACTERIZATION -> SystemState.WHEEL_RADIUS_CHARACTERIZATION;
      case ODOMETRY_TEST -> SystemState.ODOMETRY_TEST;
      default -> SystemState.IDLE;
    };
  }

  private void applyStates() {

    switch (systemState) {
      case TELEOP -> teleop();
      case ROTATION_LOCK -> rotationLock();
      case WHEEL_LOCK_WITH_X -> wheelLockWithX();
      case IDLE -> idling();
      case TAXI -> taxi();
      case SYS_ID_TRANSLATION -> sysIdTranslation();
      case SYS_ID_STEER -> sysIdSteer();
      case SYS_ID_ROTATION -> sysIdRotation();
      case WHEEL_RADIUS_CHARACTERIZATION -> wheelRadiusCharacterization();
      case ODOMETRY_TEST -> odometryTest();
      default -> idling();
    }
  }

  private void teleop() {
    swerve.setWantedState(Swerve.WantedState.TELEOP);
  }

  private void rotationLock() {
    swerve.setWantedState(Swerve.WantedState.ROTATION_LOCK);
  }

  private void wheelLockWithX() {
    swerve.setWantedState(Swerve.WantedState.WHEEL_LOCK_WITH_X);
  }

  private void idling() {
    swerve.setWantedState(Swerve.WantedState.IDLE);
  }

  private void taxi() {
    swerve.setWantedState(Swerve.WantedState.TAXI);
  }

  private void sysIdTranslation() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_TRANSLATION);
  }

  private void sysIdSteer() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_STEER);
  }

  private void sysIdRotation() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_ROTATION);
  }

  private void wheelRadiusCharacterization() {
    swerve.setWantedState(Swerve.WantedState.WHEEL_RADIUS_CHARACTERIZATION);
  }

  private void odometryTest() {
    swerve.setWantedState(Swerve.WantedState.ODOMETRY_TEST);
  }

  public void resetSwerveHeading() {
    swerve.zeroHeading();
  }

  public Command characterizeWheelRadius() {
    return swerve.getWheelRadiusCharacterizationCommand();
  }

  public Command testOdometry(double xDirection, double yDirection) {
    return swerve.getOdometryTestCommand(xDirection, yDirection);
  }

  public void setWantedRotation(Rotation2d wantedRotation) {
    swerve.setWantedRotation(wantedRotation);
  }
}
