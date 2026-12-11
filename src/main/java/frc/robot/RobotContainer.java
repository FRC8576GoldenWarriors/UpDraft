// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.orca.Orca;
import frc.robot.subsystems.orca.Orca.WantedState;
import frc.robot.subsystems.orca.OrcaConstants;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveConstants;
import frc.robot.subsystems.swerve.SwerveIOCTRE;
import frc.robot.util.PoseUtil;

public class RobotContainer {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final Orca orca;
  private final Swerve swerve;

  public RobotContainer() {
    swerve = buildSwerveSubsystem();
    orca = buildOrcaSubsystem();
    configureBindings();
  }

  private void configureBindings() {

    configureDefaultBindings();

    if (OrcaConstants.USE_ODOMETRY_TEST_MODE) {
      configureOdometryTestBindings();
    } else if (OrcaConstants.USE_SYS_ID_MODE) {
      configureSysIDBindings();
    } else {
      configureOrcaBindings();
    }
  }

  private void configureOdometryTestBindings() {
    // D-pad up and down change the distance by 0.5 m
    controller
        .povUp()
        .onTrue(
            Commands.runOnce(() -> swerve.changeOdometryTestDistance(1))
                .ignoringDisable(true)
                .withName("OdometryTestLongerDistance"));
    controller
        .povDown()
        .onTrue(
            Commands.runOnce(() -> swerve.changeOdometryTestDistance(-1))
                .ignoringDisable(true)
                .withName("OdometryTestShorterDistance"));

    // D-pad right and left change the speed by 0.5 m/s
    controller
        .povRight()
        .onTrue(
            Commands.runOnce(() -> swerve.changeOdometryTestVelocity(1))
                .ignoringDisable(true)
                .withName("OdometryTestFaster"));
    controller
        .povLeft()
        .onTrue(
            Commands.runOnce(() -> swerve.changeOdometryTestVelocity(-1))
                .ignoringDisable(true)
                .withName("OdometryTestSlower"));

    // Hold a face button to drive that way: Y forward, A backward, X left, B right.
    // This robot drives the opposite way to the commanded X and Y, so the signs are flipped.
    bindOdometryTest(controller.y(), -1, 0, "TestOdometryForward");
    bindOdometryTest(controller.a(), 1, 0, "TestOdometryBackward");
    bindOdometryTest(controller.x(), 0, -1, "TestOdometryLeft");
    bindOdometryTest(controller.b(), 0, 1, "TestOdometryRight");
  }

  // Releasing goes straight back to teleop, which holds the wheels still. IDLE would let the
  // robot coast.
  private void bindOdometryTest(Trigger button, double xDirection, double yDirection, String name) {
    button
        .onTrue(orca.commandWantedState(WantedState.ODOMETRY_TEST, "OdometryTest"))
        .whileTrue(orca.testOdometry(xDirection, yDirection).withName(name))
        .onFalse(orca.commandWantedState(WantedState.TELEOP));
  }

  private void configureDefaultBindings() {
    swerve.setDefaultCommand(
        swerve
            .runEnd(
                () ->
                    swerve.acceptControllerInput(
                        -controller.getLeftY(), -controller.getLeftX(), controller.getRightX()),
                () -> swerve.acceptControllerInput(0, 0, 0))
            .withName("AcceptTeleopInput"));

    controller
        .start()
        .onTrue(
            Commands.runOnce(orca::resetSwerveHeading)
                .ignoringDisable(true)
                .withName("ResetHeading"));

    RobotModeTriggers.disabled()
        .onTrue(orca.commandWantedState(WantedState.IDLE, "Idle").ignoringDisable(true));

    RobotModeTriggers.teleop()
        .and(() -> orca.stateEqualsAny(WantedState.IDLE, WantedState.TELEOP))
        .onTrue(orca.commandWantedState(WantedState.TELEOP, "DriveTeleop"));
  }

  private void configureSysIDBindings() {
    controller
        .rightBumper()
        .onTrue(orca.commandWantedState(OrcaConstants.WANTED_SYS_ID_STATE, "SysID"));

    controller
        .leftBumper()
        .onTrue(orca.commandWantedState(WantedState.WHEEL_RADIUS_CHARACTERIZATION, "WheelRadius"))
        .whileTrue(orca.characterizeWheelRadius().withName("CharacterizeWheelRadius"))
        .onFalse(orca.commandWantedState(WantedState.IDLE));

    controller.povRight().whileTrue(swerve.getDynamicForwardCommand());
    controller.povUp().whileTrue(swerve.getDynamicReverseCommand());
    controller.povLeft().whileTrue(swerve.getQuasistaticForwardCommand());
    controller.povDown().whileTrue(swerve.getQuasistaticReverseCommand());

    controller
        .x()
        .onTrue(orca.commandWantedState(OrcaConstants.WANTED_SYS_ID_STATE, "SysID"))
        .onTrue(
            Commands.runOnce(
                () ->
                    swerve.setWantedAbsoluteModuleRotations(
                        SwerveConstants.MODULE_ROTATIONS_FOR_ROTATION)));

    controller
        .b()
        .onTrue(
            Commands.runOnce(
                () ->
                    swerve.resetTranslation(
                        PoseUtil.getAllianceRelativeZeroPose().getTranslation())));
    controller
        .leftTrigger()
        .onTrue(orca.commandWantedState(WantedState.SYS_ID_TRANSLATION, "OdometryTest"))
        .whileTrue(orca.commandWantedState(WantedState.TAXI));
  }

  private void configureOrcaBindings() {
    controller
        .a()
        .onTrue(
            Commands.sequence(
                Commands.runOnce(() -> orca.setWantedRotation(Rotation2d.k180deg)),
                orca.commandWantedState(WantedState.ROTATION_LOCK, "RotationLock")))
        .onFalse(orca.commandWantedState(WantedState.IDLE));

    controller
        .b()
        .onTrue(orca.commandWantedState(WantedState.WHEEL_LOCK_WITH_X, "WheelLockWithX"))
        .onFalse(orca.commandWantedState(WantedState.IDLE));

    controller
        .x()
        .onTrue(orca.commandWantedState(WantedState.TAXI, "DriveTaxi"))
        .onFalse(orca.commandWantedState(WantedState.IDLE));
  }

  public Command getAutonomousCommand() {
    /* Run the routine selected from the auto chooser */
    return null;
  }

  private Swerve buildSwerveSubsystem() {
    SwerveModuleConstants<?, ?, ?>[] moduleConstants = new SwerveModuleConstants[4];

    moduleConstants[0] = TunerConstants.FrontLeft;
    moduleConstants[1] = TunerConstants.FrontRight;
    moduleConstants[2] = TunerConstants.BackLeft;
    moduleConstants[3] = TunerConstants.BackRight;

    return new Swerve(new SwerveIOCTRE(TunerConstants.DrivetrainConstants, moduleConstants));
  }

  public Swerve getSwerveSubsystem() {
    return this.swerve;
  }

  private Orca buildOrcaSubsystem() {
    return new Orca(this);
  }

  public Orca getOrcaSubsystem() {
    return this.orca;
  }
}
