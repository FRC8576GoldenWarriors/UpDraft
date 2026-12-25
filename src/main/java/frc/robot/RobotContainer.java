// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.autos.ChoreoAutos;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.cradle.Cradle;
import frc.robot.subsystems.cradle.CradleCANrangeIO;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.orca.Orca;
import frc.robot.subsystems.orca.OrcaConstants;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveIOCTRE;
import frc.robot.subsystems.transport.Transport;
import frc.robot.subsystems.transport.TransportIOTalonFx;
import java.util.function.Supplier;

public class RobotContainer {
  private final CommandXboxController controller = new CommandXboxController(0);
  private final Orca orca;
  private final Swerve swerve;
  private final Intake intake;
  private final Transport transport;
  private final Cradle cradle;
  private final ChoreoAutos choreoAutos;
  private final SendableChooser<Supplier<Command>> autoChooser = new SendableChooser<>();

  public RobotContainer() {
    swerve = buildSwerveSubsystem();
    intake = new Intake(new IntakeIOTalonFX());
    transport = new Transport(new TransportIOTalonFx());
    cradle = new Cradle(new CradleCANrangeIO());
    orca = buildOrcaSubsystem();
    choreoAutos = new ChoreoAutos(swerve);
    autoChooser.setDefaultOption("Do Nothing", Commands::none);
    autoChooser.addOption("Choreo - SimplePath", choreoAutos::simplePath);
    SmartDashboard.putData("Auto Chooser", autoChooser);
    configureBindings();
  }

  private void configureBindings() {

    swerve.setDefaultCommand(
        swerve
            .runEnd(
                () -> {
                  if (DriverStation.isTeleopEnabled()) {
                    swerve.acceptControllerInput(
                        controller.getLeftY(), controller.getLeftX(), controller.getRightX());
                  } else {
                    swerve.acceptControllerInput(0, 0, 0);
                  }
                },
                () -> swerve.acceptControllerInput(0, 0, 0))
            .withName("Accept Teleop Input"));

    controller
        .start()
        .and(RobotModeTriggers.teleop())
        .onTrue(Commands.runOnce(swerve::zeroHeading, swerve).withName("Reset Heading"));

    if (OrcaConstants.USE_SYS_ID_MODE) {
      controller
          .rightBumper()
          .and(RobotModeTriggers.teleop())
          .onTrue(
              Commands.runOnce(
                  () ->
                      orca.setWantedState(
                          OrcaConstants
                              .WANTED_SYS_ID_STATE))); // Im not sure whether to change this or not
      controller
          .x()
          .and(controller.a())
          .and(RobotModeTriggers.teleop())
          .whileTrue(swerve.getDynamicForwardCommand());
      controller
          .a()
          .and(controller.b())
          .and(RobotModeTriggers.teleop())
          .whileTrue(swerve.getDynamicReverseCommand());
      controller
          .b()
          .and(controller.y())
          .and(RobotModeTriggers.teleop())
          .whileTrue(swerve.getQuasistaticForwardCommand());
      controller
          .y()
          .and(controller.x())
          .and(RobotModeTriggers.teleop())
          .whileTrue(swerve.getQuasistaticReverseCommand());
      controller
          .leftBumper()
          .and(RobotModeTriggers.teleop())
          .whileTrue(
              swerve
                  .getWheelRadiusCharacterizationCommand()
                  .beforeStarting(
                      () -> orca.setWantedState(Orca.WantedState.WHEEL_RADIUS_CHARACTERIZATION)));
      return;
    }

    controller
        .a()
        .and(RobotModeTriggers.teleop())
        .onTrue(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.ROTATION_LOCK))
                .beforeStarting(() -> swerve.setWantedRotation(new Rotation2d(Math.PI / 4)))
                .withName("Rotation Lock"))
        .onFalse(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.IDLE))
                .onlyIf(DriverStation::isTeleopEnabled));

    controller
        .b()
        .and(RobotModeTriggers.teleop())
        .onTrue(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.WHEEL_LOCK_WITH_X))
                .withName("Wheel Lock With X"))
        .onFalse(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.IDLE))
                .onlyIf(DriverStation::isTeleopEnabled));

    controller
        .x()
        .and(RobotModeTriggers.teleop())
        .onTrue(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.TAXI))
                .withName("Drive Taxi"))
        .onFalse(
            Commands.runOnce(() -> orca.setWantedState(Orca.WantedState.IDLE))
                .onlyIf(DriverStation::isTeleopEnabled));

    // // Run SysId routines when holding back/start and X/Y.
    // // Note that each routine should be run exactly once in a single log.
    // controller.back().and(controller.y()).whileTrue(swerve.sysIdDynamic(Direction.kForward));
    // controller.back().and(controller.x()).whileTrue(swerve.sysIdDynamic(Direction.kReverse));
    // controller.start().and(controller.y()).whileTrue(swerve.sysIdQuasistatic(Direction.kForward));
    // controller.start().and(controller.x()).whileTrue(swerve.sysIdQuasistatic(Direction.kReverse));

  }

  public Command getAutonomousCommand() {
    Supplier<Command> selected = autoChooser.getSelected();
    return selected == null ? Commands.none() : selected.get();
  }

  public void prepareAutonomous() {
    swerve.stopTrajectory();
    swerve.acceptControllerInput(0, 0, 0);
    orca.setWantedState(Orca.WantedState.AUTONOMOUS);
  }

  public void prepareTeleop() {
    swerve.stopTrajectory();
    swerve.acceptControllerInput(0, 0, 0);
    orca.setWantedState(Orca.WantedState.TELEOP);
    swerve.setWantedState(Swerve.WantedState.TELEOP);
  }

  public void prepareDisabled() {
    swerve.stopTrajectory();
    orca.setWantedState(Orca.WantedState.IDLE);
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

  public Intake getIntakeSubsystem() {
    return this.intake;
  }

  public Transport getTransportSubsystem() {
    return this.transport;
  }

  public Cradle getCradleSubsystem() {
    return this.cradle;
  }

  private Orca buildOrcaSubsystem() {
    return new Orca(this);
  }

  public Orca getOrcaSubsystem() {
    return this.orca;
  }
}
