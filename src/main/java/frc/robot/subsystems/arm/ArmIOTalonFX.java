package frc.robot.subsystems.arm;

import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Rotations;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.generated.TunerConstants;
import frc.robot.util.StatusSignalRefresher;
import frc.robot.util.alertmanager.AlertManager;
import frc.robot.util.loggedtunable.LoggedTunablePIDFConstants;
import java.util.HashSet;
import java.util.function.BooleanSupplier;

public class ArmIOTalonFX implements ArmIO {

  private final TalonFX pivotTalonFX;

  private final MotionMagicVoltage pivotPositionRequest = new MotionMagicVoltage(Rotations.zero());
  private final VoltageOut pivotHomingRequest = new VoltageOut(ArmConstants.PIVOT_HOMING_VOLTAGE);
  private final NeutralOut pivotIdleRequest = new NeutralOut();

  private final LoggedTunablePIDFConstants pivotLoggedTunablePIDFConstants;

  private final BooleanSupplier pivotConnectedSignal;
  private final StatusSignal<Angle> pivotPositionSignal;
  private final StatusSignal<AngularVelocity> pivotVelocitySignal;
  private final StatusSignal<Voltage> pivotVoltageSignal;
  private final StatusSignal<Current> pivotCurrentSignal;

  private final HashSet<StatusSignal<Current>> pivotCurrentSignals = new HashSet<>();

  public ArmIOTalonFX() {
    pivotTalonFX = new TalonFX(ArmConstants.PIVOT_MOTOR, TunerConstants.kCANBus);

    // pivotLoggedTunablePIDFConstants =
    //     new LoggedTunablePIDFConstants(
    //         ArmConstants.PIVOT_TUNING_PATH,
    //         ArmConstants.TUNING_MODE_ENABLED,
    //         (values) -> {
    //           pivotTalonFX
    //               .getConfigurator()
    //               .apply(
    //                   ArmConstants.PIVOT_CONFIG
    //                       .Slot0
    //                       .withKP(values[0])
    //                       .withKI(values[1])
    //                       .withKD(values[2])
    //                       .withKS(values[3])
    //                       .withKG(values[4])
    //                       .withKV(values[5])
    //                       .withKA(values[6]));
    //         },
    //         PIDFConstants.toDoubleArray(ArmConstants.PIDF_CONSTANTS));

    pivotLoggedTunablePIDFConstants =
        new LoggedTunablePIDFConstants(
            ArmConstants.PIVOT_TUNING_PATH,
            ArmConstants.TUNING_MODE_ENABLED,
            (values) -> {
              pivotTalonFX
                  .getConfigurator()
                  .apply(
                      ArmConstants.PIVOT_CONFIG
                          .Slot0
                          .withKP(values[0])
                          .withKI(values[1])
                          .withKD(values[2])
                          .withKS(values[3])
                          .withKG(values[4])
                          .withKV(values[5])
                          .withKA(values[6]));
            },
            new double[] {
              ArmConstants.KP,
              ArmConstants.KI,
              ArmConstants.KD,
              ArmConstants.KS,
              ArmConstants.KG,
              ArmConstants.KV,
              ArmConstants.KA
            });

    pivotConnectedSignal = () -> pivotTalonFX.isConnected();
    pivotPositionSignal = pivotTalonFX.getPosition();
    pivotVelocitySignal = pivotTalonFX.getVelocity();
    pivotVoltageSignal = pivotTalonFX.getMotorVoltage();
    pivotCurrentSignal = pivotTalonFX.getStatorCurrent();
    pivotCurrentSignals.add(pivotTalonFX.getSupplyCurrent());

    AlertManager.getInstance()
        .registerAlert(
            new Alert("The Arm Pivot Motor Disconnected.", AlertType.kError), pivotConnectedSignal);

    BaseStatusSignal.setUpdateFrequencyForAll(
        ArmConstants.PIVOT_STATUS_SIGNAL_UPDATE_FREQUENCY,
        pivotPositionSignal,
        pivotVelocitySignal,
        pivotVoltageSignal,
        pivotCurrentSignal);

    StatusSignalRefresher.getInstance()
        .addStatusSignals(
            pivotPositionSignal, pivotVelocitySignal, pivotVoltageSignal, pivotCurrentSignal);

    pivotTalonFX.optimizeBusUtilization(Hertz.zero());

    pivotTalonFX.getConfigurator().apply(ArmConstants.PIVOT_CONFIG);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    inputs.pivotConnected = pivotConnectedSignal.getAsBoolean();
    inputs.pivotPosition = pivotPositionSignal.getValue();
    inputs.pivotVelocity = pivotVelocitySignal.getValue();
    inputs.pivotVoltage = pivotVoltageSignal.getValue();
    inputs.pivotCurrent = pivotCurrentSignal.getValue();
  }

  @Override
  public StatusSignal<Current>[] getCurrentSignals() {
    return pivotCurrentSignals.toArray(StatusSignal[]::new);
  }

  @Override
  public void idle() {
    pivotTalonFX.setControl(pivotIdleRequest);
  }

  @Override
  public void zero() {
    pivotTalonFX.setPosition(0);
  }

  @Override
  public void setWantedArmPosition(Angle position) {
    pivotTalonFX.setControl(pivotPositionRequest.withPosition(position));
  }

  @Override
  public boolean home(Current activeHomingCurrent, AngularVelocity activeHomingVelocity) {
    if (!atUpperHomingHardstop(activeHomingCurrent, activeHomingVelocity)) {
      pivotTalonFX.setControl(pivotHomingRequest);
      return false;
    }

    StatusCode pivotHomingStatusCode =
        pivotTalonFX.setPosition(ArmConstants.PIVOT_EXPECTED_HOMING_ZERO);

    if (pivotHomingStatusCode.isError()) return false;

    this.idle();
    return true;
  }

  @Override
  public boolean atSetpoint() {
    return pivotPositionSignal.isNear(
        pivotPositionRequest.getPositionMeasure(), ArmConstants.PIVOT_POSITION_TOLERANCE);
  }

  private boolean atUpperHomingHardstop(
      Current activeHomingCurrent, AngularVelocity activeHomingVelocity) {
    return pivotCurrentSignal.getValue().gt(ArmConstants.PIVOT_HOMING_CURRENT)
        && pivotVelocitySignal.isNear(
            ArmConstants.PIVOT_HOMING_VELOCITY, ArmConstants.PIVOT_HOMING_VELOCITY_TOLERANCE);
  }
}
