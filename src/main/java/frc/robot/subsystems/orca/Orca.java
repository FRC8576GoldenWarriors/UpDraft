// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.orca;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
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
    IDLE,

    TELEOP,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,

    HOME_INTAKE,
    HOME_ARM,
    HOME_ARM_SEQUENCE,
    HOME_ELEVATOR,

    ZERO,
    INTAKE,
    UNJAM,
    RETRACT,
    OUTTAKE,

    PICKUP_CORAL,
    HOLD_CORAL,
    SCORE_CORAL_L1,
    SCORE_CORAL_L2,
    SCORE_CORAL_L3,
    SCORE_CORAL_L4,
    DUNK_CORAL,

    PICKUP_ALGAE_FLOOR,
    PICKUP_ALGAE_LOLIPOP,
    PICKUP_ALGAE_L1,
    PICKUP_ALGAE_L2,
    SCORE_ALGAE_PROCESSOR,
    SCORE_ALGAE_BARGE
  }

  private enum SystemState implements LoggedSystemState {
    IDLE,

    TELEOP,
    SYS_ID_TRANSLATION,
    SYS_ID_STEER,
    SYS_ID_ROTATION,
    WHEEL_RADIUS_CHARACTERIZATION,

    HOMING_INTAKE,
    HOMING_ARM,
    HOMING_ARM_SEQUENCE,
    HOMING_ELEVATOR,

    ZEROING,
    INTAKING,
    UNJAMING,
    RETRACTING,
    OUTTAKING,

    PICKING_UP_CORAL,
    HOLDING_CORAL,
    SCORING_CORAL_L1,
    SCORING_CORAL_L2,
    SCORING_CORAL_L3,
    SCORING_CORAL_L4,
    DUNKING_CORAL,

    PICKING_UP_ALGAE_FLOOR,
    PICKING_UP_ALGAE_LOLIPOP,
    PICKING_UP_ALGAE_L1,
    PICKING_UP_ALGAE_L2,
    SCORING_ALGAE_PROCESSOR,
    SCORING_ALGAE_BARGE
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
      case UNJAM -> SystemState.UNJAMING;
      case RETRACT -> SystemState.RETRACTING;
      case OUTTAKE -> SystemState.OUTTAKING;
      case HOME_ELEVATOR -> SystemState.HOMING_ELEVATOR;
      case HOME_ARM_SEQUENCE -> SystemState.HOMING_ARM_SEQUENCE;
      case PICKUP_CORAL -> SystemState.PICKING_UP_CORAL;
      case HOLD_CORAL -> SystemState.HOLDING_CORAL;
      case SCORE_CORAL_L1 -> SystemState.SCORING_CORAL_L1;
      case SCORE_CORAL_L2 -> SystemState.SCORING_CORAL_L2;
      case SCORE_CORAL_L3 -> SystemState.SCORING_CORAL_L3;
      case SCORE_CORAL_L4 -> SystemState.SCORING_CORAL_L4;
      case DUNK_CORAL -> SystemState.DUNKING_CORAL;
      case PICKUP_ALGAE_FLOOR -> SystemState.PICKING_UP_ALGAE_FLOOR;
      case PICKUP_ALGAE_LOLIPOP -> SystemState.PICKING_UP_ALGAE_LOLIPOP;
      case PICKUP_ALGAE_L1 -> SystemState.PICKING_UP_ALGAE_L1;
      case PICKUP_ALGAE_L2 -> SystemState.PICKING_UP_ALGAE_L2;
      case SCORE_ALGAE_PROCESSOR -> SystemState.SCORING_ALGAE_PROCESSOR;
      case SCORE_ALGAE_BARGE -> SystemState.SCORING_ALGAE_BARGE;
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
      case UNJAMING -> unjaming();
      case RETRACTING -> retracting();
      case OUTTAKING -> outtaking();
      case HOMING_ELEVATOR -> homingElevator();
      case HOMING_ARM_SEQUENCE -> homingArmSequence();
      case PICKING_UP_ALGAE_FLOOR -> pickingUpAlgaeFloor();
      case PICKING_UP_ALGAE_L1 -> pickingUpAlgaeL1();
      case PICKING_UP_ALGAE_L2 -> pickingUpAlgaeL2();
      case PICKING_UP_ALGAE_LOLIPOP -> pickingUpAlgaeLolipop();
      case PICKING_UP_CORAL -> pickingUpCoral();
      case SCORING_ALGAE_BARGE -> scoringAlgaeBarge();
      case SCORING_ALGAE_PROCESSOR -> scoringAlgaeProcessor();
      case SCORING_CORAL_L1 -> scoringCoralL1();
      case SCORING_CORAL_L2 -> scoringCoralL2();
      case SCORING_CORAL_L3 -> scoringCoralL3();
      case SCORING_CORAL_L4 -> scoringCoralL4();
      case DUNKING_CORAL -> dunkingCoral();
      case HOLDING_CORAL -> holdingCoral();
      default -> idling();
    }
  }

  private void pickingUpAlgaeFloor() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.ALGAE_FLOOR,
        (arm.systemStateEquals(Arm.SystemState.MOVING_TO_ALGAE_FLOOR) && arm.atSetpoint())
            ? Elevator.WantedState.ALGAE_FLOOR
            : Elevator.WantedState.STANDBY,
        Claw.WantedState.PICKUP_FLOOR_ALGAE);
  }

  private void pickingUpAlgaeL1() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.ALGAE_L1,
        Elevator.WantedState.ALGAE_L1,
        Claw.WantedState.PICKUP_REEF_ALGAE);
  }

  private void pickingUpAlgaeL2() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.ALGAE_L2,
        Elevator.WantedState.ALGAE_L2,
        Claw.WantedState.PICKUP_REEF_ALGAE);
  }

  private void pickingUpAlgaeLolipop() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.ALGAE_LOLIPOP,
        Elevator.WantedState.ALGAE_LOLIPOP,
        Claw.WantedState.PICKUP_FLOOR_ALGAE);
  }

  private void pickingUpCoral() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.PICKUP_CORAL,
        (arm.systemStateEquals(Arm.SystemState.PICKING_UP_CORAL) && arm.atSetpoint())
            ? Elevator.WantedState.PICKUP_CORAL
            : Elevator.WantedState.STANDBY,
        Claw.WantedState.PICKUP_CORAL);
    if (claw.getCoralDetected()) setWantedState(WantedState.HOLD_CORAL);
  }

  private void holdingCoral() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        (elevator.systemStateEquals(Elevator.SystemState.STANDING_BY) && elevator.atSetpoint())
            ? Arm.WantedState.HOLD_CORAL
            : Arm.WantedState.PICKUP_CORAL,
        Elevator.WantedState.STANDBY,
        Claw.WantedState.IDLE);
  }

  private void scoringAlgaeBarge() {
    // TODO: Make a way to go down, the arm can hit the elevator if they move in sync
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        (elevator.systemStateEquals(Elevator.SystemState.MOVING_TO_ALGAE_BARGE)
                && elevator.atSetpoint())
            ? Arm.WantedState.ALGAE_BARGE
            : Arm.WantedState.IDLE,
        Elevator.WantedState.ALGAE_BARGE,
        Claw.WantedState.SCORE_BARGE_ALGAE);
  }

  private void scoringAlgaeProcessor() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.ALGAE_PROCESSOR,
        Elevator.WantedState.ALGAE_PROCESSOR,
        Claw.WantedState.SCORE_PROCESSOR_ALGAE);
  }

  private void scoringCoralL1() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.CORAL_L1,
        Elevator.WantedState.CORAL_L1,
        Claw.WantedState.IDLE);
  }

  private void scoringCoralL2() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.CORAL_L2,
        Elevator.WantedState.CORAL_L2,
        Claw.WantedState.IDLE);
  }

  private void scoringCoralL3() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.CORAL_L3,
        Elevator.WantedState.CORAL_L3,
        Claw.WantedState.IDLE);
  }

  private void scoringCoralL4() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        Arm.WantedState.CORAL_L4,
        Elevator.WantedState.CORAL_L4,
        Claw.WantedState.IDLE);
  }

  private void dunkingCoral() {
    setRobotWantedStates(
        Swerve.WantedState.TELEOP,
        Intake.WantedState.RETRACT,
        Transport.WantedState.IDLE,
        arm.getWantedState(),
        Elevator.WantedState.CORAL_DUNK,
        Claw.WantedState.IDLE);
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

  private void homingArmSequence() {
    setRobotWantedStates(
        Swerve.WantedState.IDLE,
        Intake.WantedState.IDLE,
        Transport.WantedState.IDLE,
        Arm.WantedState.IDLE,
        Elevator.WantedState.STANDBY,
        Claw.WantedState.IDLE);
    if (elevator.systemStateEquals(Elevator.SystemState.STANDING_BY) && elevator.atSetpoint())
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

  private void intaking() {
    swerve.setWantedState(Swerve.WantedState.TELEOP);
    intake.setWantedState(Intake.WantedState.INTAKE);
    transport.setWantedState(Transport.WantedState.TRANSPORT_IN);
    if (cradle.isHoldingFully()) setWantedState(WantedState.PICKUP_CORAL);
  }

  private void unjaming() {
    intake.setWantedState(Intake.WantedState.INTAKE);
    transport.setWantedState(Transport.WantedState.TRANSPORT_OUT);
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
    return commandWantedState(state, state.toString());
  }

  public Command commandWantedState(WantedState state, String commandName) {
    return Commands.runOnce(() -> setWantedState(state), this).withName(commandName);
  }

  public Command toggleWantedStates(WantedState firstToggleFirst, WantedState secondToggleSecond) {
    return Commands.either(
            commandWantedState(secondToggleSecond),
            commandWantedState(firstToggleFirst),
            () -> getWantedState() == firstToggleFirst)
        .withName("Toggle " + firstToggleFirst.toString() + " / " + secondToggleSecond.toString());
  }

  public Command runEnd(WantedState runState, WantedState endState, BooleanSupplier endCondition) {
    return Commands.runEnd(() -> setWantedState(runState), () -> setWantedState(endState), this)
        .until(endCondition)
        .withName("Run " + runState.toString() + " end " + endState.toString());
  }

  public Command sequence(Command... commandsToSequence) {
    return Commands.sequence(commandsToSequence)
        .withInterruptBehavior(InterruptionBehavior.kCancelIncoming);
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
