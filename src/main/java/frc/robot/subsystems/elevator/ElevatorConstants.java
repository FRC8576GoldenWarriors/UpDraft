package frc.robot.subsystems.elevator;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Centimeters;
import static edu.wpi.first.units.Units.Hertz;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Value;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Dimensionless;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.util.GearRatio;
import frc.robot.util.PIDFConstants;

public class ElevatorConstants {
  public static final String LOG_PATH = "Elevator/";
  public static final String LIFT_TUNING_PATH = "Lift";
  public static final boolean TUNING_MODE_ENABLED = true;

  public static final int LEFT_LIFT_MOTOR_ID = 35;
  public static final int RIGHT_LIFT_MOTOR_ID = 36;

  public static final GravityTypeValue GRAVITY_TYPE_VALUE = GravityTypeValue.Elevator_Static;
  public static final StaticFeedforwardSignValue STATIC_FEEDFORWARD_SIGN_VALUE =
      StaticFeedforwardSignValue.UseVelocitySign;

  public static final double KP = 18;
  public static final double KI = 0.0;
  public static final double KD = 0.08;
  public static final double KS = 0.53125;
  public static final double KG = 0.5;
  public static final double KV = 0.118;
  public static final double KA = 0.002;

  public static final PIDFConstants PIDF_CONSTANTS = new PIDFConstants(KP, KI, KD, KS, KG, KV, KA);

  // ! CURRENT LIMIT NOT CONFIGURED YET
  public static final Current LIFT_STATOR_CURRENT_LIMIT = Amps.of(110);
  public static final boolean LIFT_STATOR_CURRENT_LIMIT_ENABLED = true;
  public static final Current LIFT_SUPPLY_CURRENT_LIMIT = Amps.of(50);
  public static final boolean LIFT_SUPPLY_CURRENT_LIMIT_ENABLED = true;

  public static final InvertedValue LEFT_LIFT_INVERTED_VALUE = InvertedValue.Clockwise_Positive;
  public static final NeutralModeValue LEFT_LIFT_NEUTRAL_MODE_VALUE = NeutralModeValue.Brake;

  public static final InvertedValue RIGHT_LIFT_INVERTED_VALUE =
      InvertedValue.CounterClockwise_Positive;
  public static final NeutralModeValue RIGHT_LIFT_NEUTRAL_MODE_VALUE = NeutralModeValue.Brake;

  public static final AngularVelocity MOTION_MAGIC_ANGULAR_VELOCITY = RotationsPerSecond.of(88.013);
  public static final AngularAcceleration MOTION_MAGIC_ANGULAR_ACCELERATION =
      RotationsPerSecondPerSecond.of(1056.125);

  public static final Frequency STATUS_SIGNAL_UPDATE_FREQUENCY = Hertz.of(50);

  public static final Voltage LIFT_HOMING_VOLTAGE = Volts.of(-2);

  public static final Current LIFT_HOMING_CURRENT = Amps.of(80);
  public static final Current LIFT_HOMING_CURRENT_TOLERANCE = Amps.of(2);
  public static final LinearVelocity LIFT_HOMING_VELOCITY = MetersPerSecond.of(0);
  public static final LinearVelocity LIFT_HOMING_VELOCITY_TOLERANCE = MetersPerSecond.of(0.05);

  public static final Distance LIFT_POSITION_TOLERANCE = Centimeters.of(2);
  public static final Distance PITCH_DIAMETER = Meters.of(0.057);

  public static final GearRatio LIFT_SENSOR_TO_MECHANISM_RATIO = new GearRatio().withStage(18, 60);

  private static final Dimensionless LINEAR_TO_ANGULAR =
      Value.one().div(Value.of(Math.PI * PITCH_DIAMETER.in(Meters)));

  private static final Distance HARDSTOP_HEIGHT = Inches.of(1.0 / 8.0);

  public static final Distance PICK_UP_CORAL_POSITION = Meters.of(0.005465).minus(HARDSTOP_HEIGHT);
  public static final Distance STAND_BY_POSITION = Meters.of(0.064572).minus(HARDSTOP_HEIGHT);
  public static final Distance CORAL_L1_POSITION = Meters.of(0.194591).minus(HARDSTOP_HEIGHT);
  public static final Distance CORAL_L2_POSITION = Meters.of(0.094913).minus(HARDSTOP_HEIGHT);
  public static final Distance CORAL_L3_POSITION = Meters.of(0.553213).minus(HARDSTOP_HEIGHT);
  public static final Distance CORAL_L4_POSITION = Meters.of(1.115083).minus(HARDSTOP_HEIGHT);
  public static final Distance CORAL_DUNK_DISTANCE = Meters.of(0.05).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_L1_POSITION = Meters.of(0.420222).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_L2_POSITION = Meters.of(0.894829).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_FLOOR_POSITION = Meters.of(0.003454).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_LOLIPOP_POSITION = Meters.of(0.003629).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_BARGE_POSITION = Meters.of(1.115083).minus(HARDSTOP_HEIGHT);
  public static final Distance ALGAE_PROCESSOR_POSITION =
      Meters.of(0.003629).minus(HARDSTOP_HEIGHT);

  public static final TalonFXConfiguration LEFT_LIFT_CONFIG =
      new TalonFXConfiguration()
          .withSlot0(
              PIDFConstants.toSlot0Configs(PIDF_CONSTANTS)
                  .withGravityType(GRAVITY_TYPE_VALUE)
                  .withStaticFeedforwardSign(STATIC_FEEDFORWARD_SIGN_VALUE))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(LIFT_STATOR_CURRENT_LIMIT)
                  .withStatorCurrentLimitEnable(LIFT_STATOR_CURRENT_LIMIT_ENABLED)
                  .withSupplyCurrentLimit(LIFT_SUPPLY_CURRENT_LIMIT)
                  .withSupplyCurrentLimitEnable(LIFT_SUPPLY_CURRENT_LIMIT_ENABLED))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withInverted(LEFT_LIFT_INVERTED_VALUE)
                  .withNeutralMode(LEFT_LIFT_NEUTRAL_MODE_VALUE))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(MOTION_MAGIC_ANGULAR_VELOCITY)
                  .withMotionMagicAcceleration(MOTION_MAGIC_ANGULAR_ACCELERATION))
          .withFeedback(
              new FeedbackConfigs()
                  .withSensorToMechanismRatio(LIFT_SENSOR_TO_MECHANISM_RATIO.getRatio()));

  public static final TalonFXConfiguration RIGHT_LIFT_CONFIG =
      new TalonFXConfiguration()
          .withSlot0(
              new Slot0Configs()
                  .withGravityType(GRAVITY_TYPE_VALUE)
                  .withStaticFeedforwardSign(STATIC_FEEDFORWARD_SIGN_VALUE)
                  .withKP(KP)
                  .withKI(KI)
                  .withKD(KD)
                  .withKS(KS)
                  .withKG(KG)
                  .withKS(KV)
                  .withKA(KA))
          .withCurrentLimits(
              new CurrentLimitsConfigs()
                  .withStatorCurrentLimit(LIFT_STATOR_CURRENT_LIMIT)
                  .withStatorCurrentLimitEnable(LIFT_STATOR_CURRENT_LIMIT_ENABLED)
                  .withSupplyCurrentLimit(LIFT_SUPPLY_CURRENT_LIMIT)
                  .withSupplyCurrentLimitEnable(LIFT_SUPPLY_CURRENT_LIMIT_ENABLED))
          .withMotorOutput(
              new MotorOutputConfigs()
                  .withInverted(RIGHT_LIFT_INVERTED_VALUE)
                  .withNeutralMode(RIGHT_LIFT_NEUTRAL_MODE_VALUE))
          .withMotionMagic(
              new MotionMagicConfigs()
                  .withMotionMagicCruiseVelocity(MOTION_MAGIC_ANGULAR_VELOCITY)
                  .withMotionMagicAcceleration(MOTION_MAGIC_ANGULAR_ACCELERATION))
          .withFeedback(
              new FeedbackConfigs()
                  .withSensorToMechanismRatio(LIFT_SENSOR_TO_MECHANISM_RATIO.getRatio()));

  public static Distance angularToLinear(Angle angle) {
    return Meters.of(angle.in(Rotations) / LINEAR_TO_ANGULAR.in(Value));
  }

  public static Angle linearToAngular(Distance distance) {
    return Rotations.of(distance.in(Meters) * LINEAR_TO_ANGULAR.in(Value));
  }

  public static LinearVelocity angularToLinear(AngularVelocity angularVelocity) {
    return MetersPerSecond.of(angularVelocity.in(RotationsPerSecond) / LINEAR_TO_ANGULAR.in(Value));
  }

  public static AngularVelocity linearToAngular(LinearVelocity linearVelocity) {
    return RotationsPerSecond.of(linearVelocity.in(MetersPerSecond) * LINEAR_TO_ANGULAR.in(Value));
  }

  public static LinearAcceleration angularToLinear(AngularAcceleration angularAcceleration) {
    return MetersPerSecondPerSecond.of(
        angularAcceleration.in(RotationsPerSecondPerSecond) / LINEAR_TO_ANGULAR.in(Value));
  }

  public static AngularAcceleration linearToAngular(LinearAcceleration linearAcceleration) {
    return RotationsPerSecondPerSecond.of(
        linearAcceleration.in(MetersPerSecondPerSecond) * LINEAR_TO_ANGULAR.in(Value));
  }
}
