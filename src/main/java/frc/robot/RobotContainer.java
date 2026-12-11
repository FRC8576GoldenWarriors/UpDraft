// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.ChoreoAutos.AutoRoutines;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.arm.ArmIOTalonFX;
import frc.robot.subsystems.claw.Claw;
import frc.robot.subsystems.claw.ClawIOTalonFX;
import frc.robot.subsystems.cradle.Cradle;
import frc.robot.subsystems.cradle.CradleCANrangeIO;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.elevator.ElevatorIOTalonFX;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.orca.Orca;
import frc.robot.subsystems.orca.Orca.WantedState;
import frc.robot.subsystems.orca.OrcaConstants;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveIOCTRE;
import frc.robot.subsystems.transport.Transport;
import frc.robot.subsystems.transport.TransportIOTalonFx;

public class RobotContainer {
  private final CommandXboxController driverController = new CommandXboxController(0);
  private final Orca orca;
  private final Swerve swerve;
  private final Intake intake;
  private final Transport transport;
  private final Cradle cradle;
  private final Arm arm;
  private final Claw claw;
  private final Elevator elevator;
  private final AutoRoutines autoRoutines;

  public RobotContainer() {
    swerve = buildSwerveSubsystem();
    intake = buildIntakeSubsystem();
    transport = buildTransportSubsystem();
    cradle = buildCradleSubsystem();
    arm = buildArmSubsystem();
    claw = buildClawSubsystem();
    elevator = buildElevatorSubsystem();

    orca = buildOrcaSubsystem();
    autoRoutines = new AutoRoutines(swerve, orca);
    configureBindings();
  }

  private void configureBindings() {

    configureDefaultBindings();

    if (OrcaConstants.USE_SYS_ID_MODE) {
      configureSysIDBindings();
    } else {
      configureOrcaBindings();
    }
  }

  private void configureDefaultBindings() {
    swerve.setDefaultCommand(
        swerve
            .runEnd(
                () ->
                    swerve.acceptControllerInput(
                        driverController.getLeftY(),
                        driverController.getLeftX(),
                        driverController.getRightX()),
                () -> swerve.acceptControllerInput(0, 0, 0))
            .withName("AcceptTeleopInput"));

    driverController
        .start()
        .onTrue(Commands.runOnce(swerve::zeroHeading).withName("Reset Heading"));

    RobotModeTriggers.disabled()
        .onTrue(orca.commandWantedState(WantedState.IDLE).ignoringDisable(true));

    RobotModeTriggers.teleop()
        .and(() -> orca.stateEqualsAny(WantedState.IDLE, WantedState.TELEOP))
        .onTrue(orca.commandWantedState(WantedState.TELEOP));
  }

  private void configureSysIDBindings() {

    driverController.a().whileTrue(intake.pivotRoutine.getForwardQuasistaticCommand());
    driverController.b().whileTrue(intake.pivotRoutine.getBackwardQuasistaticCommand());
    driverController.y().whileTrue(intake.pivotRoutine.getForwardDynamicCommand());
    driverController.x().whileTrue(intake.pivotRoutine.getBackwardDynamicCommand());

    // driverController
    //     .rightBumper()
    //     .onTrue(
    //         Commands.runOnce(
    //             () ->
    //                 orca.setWantedState(
    //                     OrcaConstants
    //                         .WANTED_SYS_ID_STATE))); // Im not sure whether to change this or
    // not
    // driverController.x().and(driverController.a()).whileTrue(swerve.getDynamicForwardCommand());
    // driverController.a().and(driverController.b()).whileTrue(swerve.getDynamicReverseCommand());
    // driverController
    //     .b()
    //     .and(driverController.y())
    //     .whileTrue(swerve.getQuasistaticForwardCommand());
    // driverController
    //     .y()
    //     .and(driverController.x())
    //     .whileTrue(swerve.getQuasistaticReverseCommand());
    // driverController
    //     .leftBumper()
    //     .whileTrue(
    //         swerve
    //             .getWheelRadiusCharacterizationCommand()
    //             .beforeStarting(
    //                 () ->
    // orca.setWantedState(Orca.WantedState.WHEEL_RADIUS_CHARACTERIZATION)));
  }

  private void configureOrcaBindings() {

    // driverController
    //     .povDown()
    //     .onTrue(orca.commandWantedState(WantedState.ZERO))
    //     .onFalse(orca.commandWantedState(WantedState.IDLE));

    driverController
        .povDown()
        .onTrue(
            orca.runEnd(
                WantedState.HOME_ELEVATOR,
                WantedState.IDLE,
                () -> elevator.homed() && elevator.getWantedState() == Elevator.WantedState.HOME));
    driverController
        .povRight()
        .onTrue(
            orca.runEnd(
                WantedState.HOME_INTAKE,
                WantedState.IDLE,
                () -> intake.homed() && intake.getWantedState() == Intake.WantedState.HOME));
    driverController
        .povLeft()
        .onTrue(
            orca.runEnd(
                WantedState.HOME_ARM,
                WantedState.IDLE,
                () -> arm.homed() && arm.getWantedState() == Arm.WantedState.HOME));

    driverController
        .leftTrigger()
        .onTrue(orca.toggleWantedStates(WantedState.INTAKE, WantedState.RETRACT));

    driverController
        .leftBumper()
        .negate()
        .and(driverController.a())
        .onTrue(orca.commandWantedState(WantedState.SCORE_CORAL_L4));
    driverController
        .leftBumper()
        .negate()
        .and(driverController.b())
        .onTrue(orca.commandWantedState(WantedState.SCORE_CORAL_L3));
    driverController
        .leftBumper()
        .negate()
        .and(driverController.y())
        .onTrue(orca.commandWantedState(WantedState.SCORE_CORAL_L2));

    driverController
        .leftBumper()
        .negate()
        .and(driverController.x())
        .onTrue(orca.commandWantedState(WantedState.SCORE_CORAL_L1));
    driverController.povUp().onTrue(orca.commandWantedState(WantedState.DUNK_CORAL));

    driverController
        .leftBumper()
        .and(driverController.a())
        .onTrue(orca.commandWantedState(WantedState.PICKUP_ALGAE_FLOOR));
    driverController
        .leftBumper()
        .and(driverController.b())
        .onTrue(orca.commandWantedState(WantedState.PICKUP_ALGAE_LOLIPOP));
    driverController
        .leftBumper()
        .and(driverController.y())
        .onTrue(orca.commandWantedState(WantedState.PICKUP_ALGAE_L1));
    driverController
        .leftBumper()
        .and(driverController.x())
        .onTrue(orca.commandWantedState(WantedState.PICKUP_ALGAE_L2));

    // driverController.b().onTrue(orca.commandWantedState(WantedState.IDLE));

    driverController
        .rightTrigger(0.25)
        .and(() -> intake.getWantedState() == Intake.WantedState.RETRACT)
        .and(() -> intake.atSetpoint())
        .onTrue(orca.commandWantedState(WantedState.OUTTAKE))
        .onFalse(orca.commandWantedState(WantedState.IDLE));

    driverController
        .back()
        .onTrue(
            orca.sequence(
                orca.runEnd(
                    WantedState.HOME_INTAKE,
                    WantedState.IDLE,
                    () -> intake.homed() && intake.getWantedState() == Intake.WantedState.HOME),
                orca.runEnd(
                    WantedState.HOME_ELEVATOR,
                    WantedState.IDLE,
                    () ->
                        elevator.homed() && elevator.getWantedState() == Elevator.WantedState.HOME),
                orca.runEnd(
                    WantedState.HOME_ARM_SEQUENCE,
                    WantedState.IDLE,
                    () -> arm.homed() && arm.getWantedState() == Arm.WantedState.HOME)));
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

  private Claw buildClawSubsystem() {
    return new Claw(new ClawIOTalonFX());
  }

  public Claw getClawSubsystem() {
    return this.claw;
  }

  private Orca buildOrcaSubsystem() {
    return new Orca(this);
  }

  public Orca getOrcaSubsystem() {
    return this.orca;
  }

  private Intake buildIntakeSubsystem() {
    return new Intake(new IntakeIOTalonFX());
  }

  public Intake getIntakeSubsystem() {
    return this.intake;
  }

  private Transport buildTransportSubsystem() {
    return new Transport(new TransportIOTalonFx());
  }

  public Transport getTransportSubsystem() {
    return this.transport;
  }

  private Cradle buildCradleSubsystem() {
    return new Cradle(new CradleCANrangeIO());
  }

  public Cradle getCradleSubsystem() {
    return this.cradle;
  }

  private Arm buildArmSubsystem() {
    return new Arm(new ArmIOTalonFX());
  }

  public Arm getArmSubsystem() {
    return this.arm;
  }

  private Elevator buildElevatorSubsystem() {
    return new Elevator(new ElevatorIOTalonFX());
  }

  public Elevator getElevatorSubsystem() {
    return this.elevator;
  }
}
