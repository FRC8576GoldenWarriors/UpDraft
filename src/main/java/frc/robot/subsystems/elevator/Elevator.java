// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Meters;

import frc.robot.util.loggedimpl.LoggedSystemState;
import frc.robot.util.loggedimpl.LoggedWantedState;
import frc.robot.util.loggedtunable.LoggedTunableDouble;

public class Elevator extends ElevatorStateMachine {

  public enum WantedState implements LoggedWantedState {
    IDLE,
    PICKUP_CORAL,
    CORAL_L1,
    CORAL_L2,
    CORAL_L3,
    CORAL_L4,
    ALAGE_L1,
    ALAGE_L2,
    ALAGE_FLOOR,
    ALAGE_LOLIPOP,
    BARGE,
    HOME,
    STANDBY,
    POSITION_MANUALLY,
    ZERO
  }

  private enum SystemState implements LoggedSystemState {
    IDLING,
    PICKING_UP_CORAL,
    MOVING_TO_CORAL_L1,
    MOVING_TO_CORAL_L2,
    MOVING_TO_CORAL_L3,
    MOVING_TO_CORAL_L4,
    MOVING_TO_ALAGE_L1,
    MOVING_TO_ALAGE_L2,
    MOVING_TO_ALAGE_FLOOR,
    MOVING_TO_ALAGE_LOLIPOP,
    MOVING_TO_BARGE,
    HOMING,
    STANDING_BY,
    POSITIONING_MANUALLY,
    ZEROING
  }

  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  private WantedState wantedState = WantedState.IDLE;
  private SystemState systemState = SystemState.IDLING;

  private final LoggedTunableDouble manualPositionSetpoint;

  private boolean isHomed = false;

  public Elevator(ElevatorIO io) {
    super(ElevatorConstants.LOG_PATH, io.getCurrentSignals());
    this.io = io;
    manualPositionSetpoint =
        this.newSubsystemLoggedTunableDouble(
            "ManualSetpoint", (value) -> {}, ElevatorConstants.TUNING_MODE_ENABLED);
  }

  public void setWantedState(WantedState wantedState) {
    this.wantedState = wantedState;
  }

  public WantedState getWantedState() {
    return wantedState;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    processInputs(inputs);

    systemState = handleStateTransition();

    recordWantedState(wantedState);
    recordSystemState(systemState);
    record("IsHomed", isHomed);
    record("atSetpoint", atSetpoint());

    applyStates();
  }

  private SystemState handleStateTransition() {
    return switch (wantedState) {
      case IDLE -> SystemState.IDLING;
      case PICKUP_CORAL -> SystemState.PICKING_UP_CORAL;
      case CORAL_L1 -> SystemState.MOVING_TO_CORAL_L1;
      case CORAL_L2 -> SystemState.MOVING_TO_CORAL_L2;
      case CORAL_L3 -> SystemState.MOVING_TO_CORAL_L3;
      case CORAL_L4 -> SystemState.MOVING_TO_CORAL_L4;
      case ALAGE_L1 -> SystemState.MOVING_TO_ALAGE_L1;
      case ALAGE_L2 -> SystemState.MOVING_TO_ALAGE_L2;
      case ALAGE_FLOOR -> SystemState.MOVING_TO_ALAGE_FLOOR;
      case ALAGE_LOLIPOP -> SystemState.MOVING_TO_ALAGE_LOLIPOP;
      case BARGE -> SystemState.MOVING_TO_BARGE;
      case HOME -> SystemState.HOMING;
      case STANDBY -> SystemState.STANDING_BY;
      case POSITION_MANUALLY -> SystemState.POSITIONING_MANUALLY;
      case ZERO -> SystemState.ZEROING;
      default -> SystemState.IDLING;
    };
  }

  private void applyStates() {
    switch (systemState) {
      case IDLING -> idling();
      case PICKING_UP_CORAL -> pickingUpCoral();
      case MOVING_TO_CORAL_L1 -> movingToCoralL1();
      case MOVING_TO_CORAL_L2 -> movingToCoralL2();
      case MOVING_TO_CORAL_L3 -> movingToCoralL3();
      case MOVING_TO_CORAL_L4 -> movingToCoralL4();
      case MOVING_TO_ALAGE_L1 -> movingToAlageL1();
      case MOVING_TO_ALAGE_L2 -> movingToAlageL2();
      case MOVING_TO_ALAGE_FLOOR -> movingToAlageFloor();
      case MOVING_TO_ALAGE_LOLIPOP -> movingToAlageLolipop();
      case MOVING_TO_BARGE -> movingToBarge();
      case HOMING -> homing();
      case STANDING_BY -> standingBy();
      case POSITIONING_MANUALLY -> positioningManually();
      case ZEROING -> zeroing();
      default -> idling();
    }
  }

  @Override
  protected void idling() {
    io.idle();
  }

  @Override
  protected void pickingUpCoral() {
    io.setWantedPosition(ElevatorConstants.PICK_UP_CORAL_POSITION);
  }

  @Override
  protected void standingBy() {
    io.setWantedPosition(ElevatorConstants.STAND_BY_POSITION);
  }

  @Override
  protected void movingToCoralL1() {
    io.setWantedPosition(ElevatorConstants.CORAL_L1_POSITION);
  }

  @Override
  protected void movingToCoralL2() {
    io.setWantedPosition(ElevatorConstants.CORAL_L2_POSITION);
  }

  @Override
  protected void movingToCoralL3() {
    io.setWantedPosition(ElevatorConstants.CORAL_L3_POSITION);
  }

  @Override
  protected void movingToCoralL4() {
    io.setWantedPosition(ElevatorConstants.CORAL_L4_POSITION);
  }

  @Override
  protected void movingToAlageL1() {
    io.setWantedPosition(ElevatorConstants.ALGAE_L1_POSITION);
  }

  @Override
  protected void movingToAlageL2() {
    io.setWantedPosition(ElevatorConstants.ALGAE_L2_POSITION);
  }

  @Override
  protected void movingToAlageFloor() {
    io.setWantedPosition(ElevatorConstants.ALGAE_FLOOR_POSITION);
  }

  @Override
  protected void movingToAlageLolipop() {
    io.setWantedPosition(ElevatorConstants.ALGAE_LOLIPOP_POSITION);
  }

  @Override
  protected void movingToBarge() {
    io.setWantedPosition(ElevatorConstants.ALGAE_BARGE_POSITION);
  }

  @Override
  protected void homing() {
    this.isHomed = io.home();
    if (this.isHomed) {
      setWantedState(WantedState.IDLE);
    }
  }

  @Override
  protected void positioningManually() {
    io.setWantedPosition(Meters.of(manualPositionSetpoint.getAsDouble()));
  }

  @Override
  protected void zeroing() {
    io.zero();
  }

  public boolean homed() {
    return isHomed;
  }

  public boolean atSetpoint() {
    return io.atSetpoint();
  }
}
