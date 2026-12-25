package frc.robot.subsystems.claw;

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.generated.TunerConstants;
import frc.robot.util.StatusSignalRefresher;
import frc.robot.util.alertmanager.AlertManager;
import java.util.HashSet;
import java.util.function.BooleanSupplier;

public class ClawIOTalonFX implements ClawIO {

  private final TalonFX rollerTalonFX;

  private final DigitalInput coralPhotoelectric;

  private final VoltageOut rollerVoltageRequest = new VoltageOut(Volts.zero());
  private final NeutralOut rollerIdleRequest = new NeutralOut();

  private final BooleanSupplier rollerConnectedSignal;
  private final StatusSignal<Angle> rollerPositionSignal;
  private final StatusSignal<AngularVelocity> rollerVelocitySignal;
  private final StatusSignal<Voltage> rollerVoltageSignal;
  private final StatusSignal<Current> rollerStatorCurrentSignal;
  private final StatusSignal<Current> rollerSupplyCurrentSignal;
  private final StatusSignal<ControlModeValue> rollerControlModeValueSignal;

  private final HashSet<StatusSignal<Current>> rollerCurrentSignals = new HashSet<>();

  private boolean hasCoralEmpirical = false;

  public ClawIOTalonFX() {
    rollerTalonFX = new TalonFX(ClawConstants.ROLLER_MOTOR_ID, TunerConstants.kCANBus);

    coralPhotoelectric = new DigitalInput(ClawConstants.CORAL_DIGITAL_INPUT_ID);

    rollerConnectedSignal = () -> rollerTalonFX.isConnected();
    rollerPositionSignal = rollerTalonFX.getPosition();
    rollerVelocitySignal = rollerTalonFX.getVelocity();
    rollerVoltageSignal = rollerTalonFX.getMotorVoltage();
    rollerStatorCurrentSignal = rollerTalonFX.getStatorCurrent();
    rollerSupplyCurrentSignal = rollerTalonFX.getSupplyCurrent();
    rollerControlModeValueSignal = rollerTalonFX.getControlMode();
    rollerCurrentSignals.add(rollerSupplyCurrentSignal);

    AlertManager.getInstance()
        .registerAlert(
            new Alert("The Claw Roller Motor is Disconnected", AlertType.kError),
            rollerConnectedSignal);

    rollerTalonFX.optimizeBusUtilization(Hertz.zero());

    BaseStatusSignal.setUpdateFrequencyForAll(
        ClawConstants.STATUS_SIGNAL_UPDATE_FREQUENCY,
        rollerPositionSignal,
        rollerVelocitySignal,
        rollerVoltageSignal,
        rollerStatorCurrentSignal,
        rollerControlModeValueSignal);

    StatusSignalRefresher.getInstance()
        .addStatusSignals(
            rollerPositionSignal,
            rollerVelocitySignal,
            rollerVoltageSignal,
            rollerStatorCurrentSignal,
            rollerSupplyCurrentSignal,
            rollerControlModeValueSignal);

    rollerTalonFX.getConfigurator().apply(ClawConstants.ROLLER_CONFIG);
  }

  @Override
  public void updateInputs(ClawIOInputs inputs) {
    inputs.rollerConnected = rollerConnectedSignal.getAsBoolean();
    inputs.rollerPosition = rollerPositionSignal.getValue();
    inputs.rollerVelocity = rollerVelocitySignal.getValue();
    inputs.rollerVoltage = rollerVoltageSignal.getValue();
    inputs.rollerStatorCurrent = rollerStatorCurrentSignal.getValue();
    inputs.rollerSupplyCurrent = rollerSupplyCurrentSignal.getValue();

    if (rollerControlModeValueSignal.getValue().equals(ControlModeValue.VoltageOut)) {
      hasCoralEmpirical =
          inputs.rollerStatorCurrent.gt(ClawConstants.ROLLER_CURRENT_DETECTION_LOWER_LIMIT)
              && inputs.rollerStatorCurrent.lt(ClawConstants.ROLLER_CURRENT_DETECTION_UPPER_LIMIT)
              && inputs.rollerVelocity.lt(ClawConstants.ROLLER_VELOCITY_UPPER_LIMIT);
    }

    if (DriverStation.isDisabled()) hasCoralEmpirical = false;

    inputs.digitalInputCoral = hasCoralEmpirical;
  }

  @Override
  public StatusSignal<Current>[] getCurrentSignals() {
    return rollerCurrentSignals.toArray(StatusSignal[]::new);
  }

  @Override
  public void idle() {
    rollerTalonFX.setControl(rollerIdleRequest);
  }

  @Override
  public void setWantedDutyCycle(double dutyCycle) {
    rollerTalonFX.setControl(rollerVoltageRequest.withOutput(Volts.of(12).times(dutyCycle)));
  }
}
