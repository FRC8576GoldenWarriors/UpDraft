// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.orca;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.RobotContainer;
import frc.robot.subsystems.arm.Arm;
import frc.robot.subsystems.claw.Claw;
import frc.robot.subsystems.cradle.Cradle;
import frc.robot.subsystems.elevator.Elevator;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.transport.Transport;
import frc.robot.util.loggedimpl.LoggedSubsystem;
import frc.robot.util.loggedimpl.LoggedSystemState;
import frc.robot.util.loggedimpl.LoggedWantedState;
import java.util.Arrays;
import java.util.function.BooleanSupplier;

public class Orca extends LoggedSubsystem {
  /** Creates a new Orca. */
  private final RobotContainer robotContainer;

  private final Swerve swerve;
  private final Intake intake;
  private final Transport transport;
  private final Cradle cradle;
  private final Arm arm;
  private final Claw claw;
  private final Elevator elevator;

  public enum WantedState implements LoggedWantedState {
    // Swerve States
    TELEOP,
    IDLE,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,
    ZERO,
    INTAKE,
    RETRACT,
    OUTTAKE,
    HOLD,
    HOME_INTAKE,
    HOME_ARM,
    HOME_ARM_SEQUENCE,
    HOME_ELEVATOR,
    GRAB,
  }

  private enum SystemState implements LoggedSystemState {
    // Swerve States
    TELEOP,
    IDLE,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,
    ZEROING,
    INTAKING,
    RETRACTING,
    OUTTAKING,
    HOLDING,
    HOMING_INTAKE,
    HOMING_ARM,
    HOMING_ELEVATOR,
    HOMING_ARM_SEQUENCE,
    GRABBING,
  }

  private WantedState wantedState = WantedState.IDLE;
  private SystemState systemState = SystemState.IDLE;

  public Orca(RobotContainer robotContainer) {
    super(OrcaConstants.LOG_PATH, null, true);
    this.robotContainer = robotContainer;
    this.swerve = robotContainer.getSwerveSubsystem();
    this.intake = robotContainer.getIntakeSubsystem();
    this.transport = robotContainer.getTransportSubsystem();
    this.cradle = robotContainer.getCradleSubsystem();
    this.claw = robotContainer.getClawSubsystem();
    this.arm = robotContainer.getArmSubsystem();
    this.elevator = robotContainer.getElevatorSubsystem();
  }

  @Override
  public void periodic() {

    // ! Add a method to track robot state. Should include pose, chassisSpeed, and other important
    // state data.

    systemState = handleStateTransitions();

    recordWantedState(wantedState);
    recordSystemState(systemState);

    applyStates();
  }

  private SystemState handleStateTransitions() {
    return switch (wantedState) {
      case TELEOP -> SystemState.TELEOP;
      case IDLE -> SystemState.IDLE;
      case SYS_ID_TRANSLATION -> SystemState.SYS_ID_TRANSLATION;
      case SYS_ID_STEER -> SystemState.SYS_ID_STEER;
      case SYS_ID_ROTATION -> SystemState.SYS_ID_ROTATION;
      case WHEEL_RADIUS_CHARACTERIZATION -> SystemState.WHEEL_RADIUS_CHARACTERIZATION;
      case HOME_INTAKE -> SystemState.HOMING_INTAKE;
      case HOME_ARM -> SystemState.HOMING_ARM;
      case ZERO -> SystemState.ZEROING;
      case INTAKE -> SystemState.INTAKING;
      case RETRACT -> SystemState.RETRACTING;
      case OUTTAKE -> SystemState.OUTTAKING;
      case HOLD -> SystemState.HOLDING;
      case GRAB -> SystemState.GRABBING;
      case HOME_ELEVATOR -> SystemState.HOMING_ELEVATOR;
      case HOME_ARM_SEQUENCE -> SystemState.HOMING_ARM_SEQUENCE;
      default -> SystemState.IDLE;
    };
  }

  private void applyStates() {

    switch (systemState) {
      case TELEOP -> teleop();
      case IDLE -> idling();
      case SYS_ID_TRANSLATION -> sysIdTranslation();
      case SYS_ID_STEER -> sysIdSteer();
      case SYS_ID_ROTATION -> sysIdRotation();
      case WHEEL_RADIUS_CHARACTERIZATION -> wheelRadiusCharacterization();
      case HOMING_INTAKE -> homeIntake();
      case HOMING_ARM -> homingArm();
      case ZEROING -> zeroing();
      case INTAKING -> intaking();
      case RETRACTING -> retracting();
      case OUTTAKING -> outtaking();
      case HOLDING -> holding();
      case GRABBING -> grabbing();
      case HOMING_ELEVATOR -> homingElevator();
      case HOMING_ARM_SEQUENCE -> homingArmSequence();
      default -> idling();
    }
  }

  private void teleop() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        (intake.homed()) ? Intake.WantedState.RETRACT : Intake.WantedState.IDLE,
        Transport.WantedState.IDLE,
        (arm.homed()) ? Arm.WantedState.STANDBY : Arm.WantedState.IDLE,
        (elevator.homed()) ? Elevator.WantedState.STANDBY : Elevator.WantedState.IDLE,
        Claw.WantedState.IDLE);
  }

  private void homingElevator() {
    elevator.setWantedState(Elevator.WantedState.HOME);
  }

  private void homeIntake() {
    intake.setWantedState(Intake.WantedState.HOME);
  }

  private void homingArm() {
    arm.setWantedState(Arm.WantedState.HOME);
  }

  private void idling() {
    swerve.setWantedState(Swerve.WantedState.IDLE);
    claw.setWantedState(Claw.WantedState.IDLE);
    intake.setWantedState(Intake.WantedState.IDLE);
    transport.setWantedState(Transport.WantedState.IDLE);
    arm.setWantedState(Arm.WantedState.IDLE);
    elevator.setWantedState(Elevator.WantedState.IDLE);
  }

  private void zeroing() {
    arm.setWantedState(Arm.WantedState.ZERO);
  }

  private void sysIdTranslation() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_TRANSLATION);
  }

  private void sysIdSteer() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_STEER);
  }

  private void l1ing() {}

  private void homingArmSequence() {
    setRobotWantedStates(
        Swerve.WantedState.IDLE,
        Intake.WantedState.IDLE,
        Transport.WantedState.IDLE,
        Arm.WantedState.IDLE,
        Elevator.WantedState.STANDBY,
        Claw.WantedState.IDLE);
    if (elevator.atSetpoint())
      setRobotWantedStates(
          Swerve.WantedState.IDLE,
          Intake.WantedState.IDLE,
          Transport.WantedState.IDLE,
          Arm.WantedState.HOME,
          Elevator.WantedState.STANDBY,
          Claw.WantedState.IDLE);
  }

  private void sysIdRotation() {
    swerve.setWantedState(Swerve.WantedState.SYS_ID_ROTATION);
  }

  private void wheelRadiusCharacterization() {
    swerve.setWantedState(Swerve.WantedState.WHEEL_RADIUS_CHARACTERIZATION);
  }

  private void grabbing() {
    claw.setWantedState(Claw.WantedState.PICKUP_CORAL);
    if (claw.getCoralDetected()) this.setWantedState(WantedState.IDLE);
  }

  private void intaking() {
    if (cradle.isHoldingPartially()) {
      setWantedState(WantedState.HOLD);
    }
    swerve.setWantedState(Swerve.WantedState.TELEOP);
    intake.setWantedState(Intake.WantedState.INTAKE);
    transport.setWantedState(Transport.WantedState.TRANSPORT_IN);
  }

  private void holding() {
    swerve.setWantedState(Swerve.WantedState.TELEOP);
    intake.setWantedState(Intake.WantedState.RETRACT);
    transport.setWantedState(Transport.WantedState.IDLE);
  }

  private void retracting() {
    swerve.setWantedState(Swerve.WantedState.TELEOP);
    intake.setWantedState(Intake.WantedState.RETRACT);
    transport.setWantedState(Transport.WantedState.IDLE);
  }

  private void outtaking() {
    swerve.setWantedState(Swerve.WantedState.TELEOP);
    intake.setWantedState(Intake.WantedState.RETRACT);
    transport.setWantedState(Transport.WantedState.TRANSPORT_OUT);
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

  public Command toggleWantedStates(WantedState firstToggleFirst, WantedState secondToggleSecond) {
    return Commands.either(
            commandWantedState(secondToggleSecond),
            commandWantedState(firstToggleFirst),
            () -> getWantedState() == firstToggleFirst)
        .withName("Toggle " + firstToggleFirst.toString() + " / " + secondToggleSecond.toString());
  }

  public Command runEnd(WantedState runState, WantedState endState, BooleanSupplier endCondition) {
    return Commands.runEnd(() -> setWantedState(runState), () -> setWantedState(endState))
        .until(endCondition);
  }

  public WantedState getWantedState() {
    return this.wantedState;
  }

  public boolean stateEquals(WantedState state) {
    return this.wantedState == state;
  }

  public boolean stateEqualsAny(WantedState... states) {
    return Arrays.stream(states).anyMatch(this::stateEquals);
  }

  private void setRobotWantedStates(
      Swerve.WantedState swerveWantedState,
      Intake.WantedState intakeWantedState,
      Transport.WantedState transportWantedState,
      Arm.WantedState armWantedState,
      Elevator.WantedState elevatorWantedState,
      Claw.WantedState clawWantedState) {
    swerve.setWantedState(swerveWantedState);
    intake.setWantedState(intakeWantedState);
    transport.setWantedState(transportWantedState);
    arm.setWantedState(armWantedState);
    elevator.setWantedState(elevatorWantedState);
    claw.setWantedState(clawWantedState);
  }
}
