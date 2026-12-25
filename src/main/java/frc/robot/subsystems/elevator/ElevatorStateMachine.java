package frc.robot.subsystems.elevator;

import com.ctre.phoenix6.StatusSignal;
import edu.wpi.first.units.measure.Current;
import frc.robot.util.loggedimpl.LoggedSubsystem;

abstract class ElevatorStateMachine extends LoggedSubsystem {

  public ElevatorStateMachine(String logPath, StatusSignal<Current>[] elevatorCurrentSignals) {
    super(logPath, elevatorCurrentSignals);
  }

  protected abstract void idling();

  protected abstract void pickingUpCoral();

  protected abstract void movingToCoralL1();

  protected abstract void movingToCoralL2();

  protected abstract void movingToCoralL3();

  protected abstract void movingToCoralL4();

  protected abstract void dunkingCoral();

  protected abstract void movingToAlgaeL1();

  protected abstract void movingToAlgaeL2();

  protected abstract void movingToAlgaeFloor();

  protected abstract void movingToAlgaeLolipop();

  protected abstract void movingToBarge();

  protected abstract void movingToAlgaeProcessor();

  protected abstract void homing();

  protected abstract void standingBy();

  protected abstract void positioningManually();

  protected abstract void zeroing();
}
