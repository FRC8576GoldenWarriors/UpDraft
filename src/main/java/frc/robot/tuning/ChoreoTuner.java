package frc.robot.tuning;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import choreo.Choreo;
import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.orca.Orca;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveConstants;
import frc.robot.subsystems.swerve.SwerveIOCTRE;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

public class ChoreoTuner {
  public static final double ROBOT_MASS_LBS = 110.6;
  public static final double WHEEL_RADIUS_INCHES = 2.0;
  public static final double GEARING = 6.026785714;
  public static final double MODULE_X_INCHES = 11.875;
  public static final double MODULE_Y_INCHES = 11.875;
  public static final double BUMPER_FRONT_INCHES = 17.85;
  public static final double BUMPER_BACK_INCHES = 17.85;
  public static final double BUMPER_SIDE_INCHES = 17.448;
  public static final double MOTOR_MAX_RPM = 4800;
  public static final double MOTOR_MAX_TORQUE_NM = 1.55;
  public static final double WHEEL_COF = 1.49;

  public static final String[] LIMELIGHTS = {"bltag", "brtag"};

  public static final boolean CORRECT_POSE_WITH_LIMELIGHT = true;

  public static final double DEFAULT_SPACE_FEET = 6.5;

  public static final String[] PATHS = {
    "blue2first",
    "algae1",
    "algae2",
    "blue2second",
    "blue2third",
    "blue24th",
    "red4first",
    "red4second",
    "red4third"
  };

  public static final double MOTOR_KT = 0.0194;

  public static final double MOTOR_OHMS = 12.0 / 366.0;

  private static final double SYSID_RAMP_VOLTS_PER_SEC = 1.0;

  private static final double SYSID_STEP_VOLTS = 2.0;
  private static final double SYSID_MAX_SECONDS = 3.5;
  private static final double SYSID_STEP_SECONDS = 0.5;

  private static final int SYSID_STEP_REPEATS = 3;

  private static final double SYSID_MAX_SPIN_RAD = 4.0 * Math.PI;

  private static final double BRAKE_MPS2 = 4.0;
  private static final double RETURN_MPS = 1.2;

  private static final double SLIP_MAX_AMPS = 120.0;
  private static final double SLIP_RAMP_VOLTS_PER_SEC = 1.0;
  private static final double SLIP_MAX_VOLTS = 6.0;
  private static final double SLIP_MOTOR_RPS = 4.0;

  private static final double KP_LIMIT = 8.0;
  private static final double KP_BACKOFF = 0.8;

  private static final double[] DRIVE_KP_LADDER = {0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5};
  private static final double DRIVE_STEP_MPS = 1.0;
  private static final double DRIVE_STEP_SECONDS = 0.45;

  private static final int ERASE_HOLD_SECONDS = 5;

  private static final int RESULTS_VERSION = 4;

  private static final double KP_MAX_OVERSHOOT = 0.05;
  private static final double[] KP_LADDER = {0.6, 0.8, 1.0, 1.25, 1.5, 1.9};

  private static final double MAX_CORRECTION_MPS = 1.5;
  private static final double MAX_CORRECTION_RAD_PER_SEC = Math.PI;
  private static final double DEFAULT_TRANSLATION_KP = 2.0;
  private static final double DEFAULT_HEADING_KP = 3.0;

  private static final double SAFETY = 0.9;
  private static final double GRAVITY = 9.80665;

  private static final double CONFIG_RADIUS = Units.inchesToMeters(WHEEL_RADIUS_INCHES);
  private static final double BASE_RADIUS =
      Units.inchesToMeters(Math.hypot(MODULE_X_INCHES, MODULE_Y_INCHES));
  private static final double CONFIG_12V_SPEED = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);

  private static final String NOT_MEASURED = "  (your config, not measured yet)";
  private static final String KEY = "ChoreoTuner/";

  public enum Test {
    DRIVE_SYSID("1 Drive SysId (kS kV kA)", "DRIVES FORWARD then BACK, twice"),
    ROTATION_SYSID("2 Rotation SysId (MOI)", "SPINS IN PLACE, faster, both ways"),
    FULL_POWER("3 Full power burst (torque, grip)", "LAUNCHES FORWARD HARD, brakes, then backs up"),
    DRIVE_KP("4 Drive motor kP", "makes SHORT JERKS FORWARD and BACK"),
    PATH_KP("5 Path-following kP", "DRIVES FORWARD and BACK, then twists in place"),
    LIMELIGHT(
        "6 Limelight pose correction",
        "DRIVES 2 FT FORWARD, 1.5 FT LEFT and twists. A tag must stay in view, 5 to 10 ft away"),
    CHOREO_PATH("7 Drive a Choreo path", "DRIVES THE PICKED PATH from where it sits"),
    WHEEL_SLIP(
        "Optional: grip on a wall", "PUSHES FORWARD. Front bumper must already touch a solid wall");

    final String label;
    final String motion;

    Test(String label, String motion) {
      this.label = label;
      this.motion = motion;
    }
  }

  private final SwerveIOCTRE io;
  private final Swerve swerve;
  private final Orca orca;
  private final List<TalonFX> driveMotors = new ArrayList<>();
  private final SendableChooser<Runnable> chooser = new SendableChooser<>();
  private final SendableChooser<String> pathChooser = new SendableChooser<>();

  private final SwerveRequest.SysIdSwerveTranslation straightVolts =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SwerveRequest.SysIdSwerveRotation spinVolts =
      new SwerveRequest.SysIdSwerveRotation();

  private final SwerveRequest.ApplyRobotSpeeds speedRequest =
      new SwerveRequest.ApplyRobotSpeeds()
          .withDesaturateWheelSpeeds(SwerveConstants.DESATURATE_WHEEL_SPEEDS)
          .withDriveRequestType(SwerveConstants.DRIVE_REQUEST_TYPE)
          .withSteerRequestType(SwerveConstants.STEER_REQUEST_TYPE);

  private final Vision vision = new Vision();

  private Test selected = null;
  private Test runningTest = null;
  private List<Test> toErase = List.of();
  private String abortReason = null;

  private Pose2d fenceOrigin = new Pose2d();
  private double fenceForward = 0.0;
  private double fenceOther = 0.0;
  private boolean fenceOn = false;
  private double blockedSince = Double.NaN;
  private double startYaw = 0.0;

  public ChoreoTuner(SwerveIOCTRE io, Swerve swerve, Orca orca) {
    this.io = io;
    this.swerve = swerve;
    this.orca = orca;
    for (int i = 0; i < 4; i++) {
      driveMotors.add(io.getModule(i).getDriveMotor());
    }

    if (Preferences.getInt(KEY + "Version", 0) != RESULTS_VERSION) {
      for (Test test : Test.values()) {
        Preferences.setBoolean(KEY + "Done/" + test.name(), false);
      }
      Preferences.setInt(KEY + "Version", RESULTS_VERSION);
    }

    warnIfDifferent("Wheel radius", CONFIG_RADIUS, TunerConstants.FrontLeft.WheelRadius);
    warnIfDifferent("Gearing", GEARING, TunerConstants.FrontLeft.DriveMotorGearRatio);
    warnIfDifferent(
        "Module X", Units.inchesToMeters(MODULE_X_INCHES), TunerConstants.FrontLeft.LocationX);
    warnIfDifferent(
        "Module Y", Units.inchesToMeters(MODULE_Y_INCHES), TunerConstants.FrontLeft.LocationY);

    chooser.setDefaultOption("AUTOMATIC (next unfinished tests)", () -> selected = null);
    for (Test test : Test.values()) {
      chooser.addOption("Redo " + test.label, () -> selected = test);
    }
    for (Test test : Test.values()) {
      chooser.addOption("ERASE only " + test.label, () -> toErase = List.of(test));
    }
    chooser.addOption(
        "ERASE all saved results (hold 5 seconds)", () -> toErase = List.of(Test.values()));
    SmartDashboard.putData(KEY + "Test", chooser);
    pathChooser.setDefaultOption(PATHS[0], PATHS[0]);
    for (int i = 1; i < PATHS.length; i++) {
      pathChooser.addOption(PATHS[i], PATHS[i]);
    }
    SmartDashboard.putData(KEY + "Path", pathChooser);
    SmartDashboard.putNumber(KEY + "SpaceFeet", DEFAULT_SPACE_FEET);
    publishResults();
    publishNextStep();
  }

  private static void warnIfDifferent(String name, double config, double code) {
    if (Math.abs(config / code - 1.0) > 0.01) {
      DriverStation.reportWarning(
          String.format(
              "[ChoreoTuner] %s is %.4f in the tuner config but %.4f in TunerConstants.",
              name, config, code),
          false);
    }
  }

  public void bindTo(Trigger button) {
    button
        .and(RobotModeTriggers.teleop())
        .and(() -> !DriverStation.isFMSAttached())
        .whileTrue(tune());
  }

  public Command tune() {
    return Commands.defer(this::buildSelected, Set.of(swerve)).withName("ChoreoTuner");
  }

  private Command buildSelected() {
    toErase = List.of();
    Runnable choice = chooser.getSelected();
    if (choice != null) {
      choice.run();
    }
    if (!toErase.isEmpty()) {
      return erase(toErase);
    }

    List<Test> queue = new ArrayList<>();
    if (selected != null) {
      queue.add(selected);
    } else {
      queue.addAll(nextTests());
    }
    if (queue.isEmpty()) {
      say("All tests are done. Copy the numbers from ChoreoTuner/Results.");
      return Commands.none();
    }

    abortReason = null;
    Command[] steps = new Command[queue.size()];
    for (int i = 0; i < steps.length; i++) {
      Test test = queue.get(i);
      steps[i] =
          Commands.sequence(
              Commands.runOnce(() -> say("RUNNING " + test.label + " (let go to stop)")),
              Commands.runOnce(() -> startFence(test)),
              Commands.defer(() -> build(test), Set.of(swerve)),
              faceStart(test),
              Commands.runOnce(() -> finish(test)));
    }

    return Commands.sequence(takeControl(), Commands.sequence(steps))
        .until(
            () -> {
              checkSafety();
              return abortReason != null;
            })
        .finallyDo(
            interrupted -> {
              stop();
              fenceOn = false;
              runningTest = null;
              orca.setWantedState(
                  DriverStation.isTeleopEnabled()
                      ? Orca.WantedState.TELEOP
                      : Orca.WantedState.IDLE);
              if (abortReason != null) {
                say("STOPPED: " + abortReason);
              } else {
                publishNextStep();
                if (interrupted && Math.abs(startAngleError()) > Math.toRadians(10.0)) {
                  say(
                      "CAREFUL: the robot is facing a new direction because you let go early. Point its"
                          + " front at the open floor, then hold the button.");
                }
              }
              System.out.println(Preferences.getString(KEY + "Report", ""));
            });
  }

  private Command erase(List<Test> tests) {
    String what = tests.size() == 1 ? tests.get(0).label : "ALL results";
    List<Command> steps = new ArrayList<>();
    for (int i = ERASE_HOLD_SECONDS; i > 0; i--) {
      int left = i;
      steps.add(
          Commands.runOnce(() -> say("ERASING " + what + " in " + left + ". Let go to keep it.")));
      steps.add(Commands.waitSeconds(1.0));
    }
    return Commands.sequence(steps.toArray(new Command[0]))
        .finallyDo(
            interrupted -> {
              if (interrupted) {
                say("Nothing was erased. To erase, hold for " + ERASE_HOLD_SECONDS + " seconds.");
                return;
              }
              for (Test test : tests) {
                Preferences.setBoolean(KEY + "Done/" + test.name(), false);
              }
              publishResults();
              say("Erased " + what + ". Set the Test menu back to AUTOMATIC.");
            });
  }

  private List<Test> nextTests() {
    for (Test test : Test.values()) {
      if (test == Test.WHEEL_SLIP || (test == Test.LIMELIGHT && !vision.isConnected())) {
        continue;
      }
      if (!isDone(test)) {
        return List.of(test);
      }
    }
    return List.of();
  }

  private static double spaceMeters() {
    double feet = SmartDashboard.getNumber(KEY + "SpaceFeet", DEFAULT_SPACE_FEET);
    return Units.feetToMeters(MathUtil.clamp(feet, 5.0, 16.0));
  }

  private void startFence(Test test) {
    boolean spins = test == Test.ROTATION_SYSID;
    fenceOrigin = io.getState().Pose;
    startYaw = yawRad();
    runningTest = test;
    fenceForward = spins ? 0.5 : spaceMeters() + 0.3;
    fenceOther =
        switch (test) {
          case CHOREO_PATH -> spaceMeters() + 0.3;
          case LIMELIGHT -> 0.8;
          default -> 0.5;
        };
    blockedSince = Double.NaN;

    fenceOn = test != Test.WHEEL_SLIP;
  }

  private void checkSafety() {
    if (!fenceOn) {
      return;
    }
    Translation2d moved =
        io.getState()
            .Pose
            .getTranslation()
            .minus(fenceOrigin.getTranslation())
            .rotateBy(fenceOrigin.getRotation().unaryMinus());
    if (moved.getX() > fenceForward
        || moved.getX() < -fenceOther
        || Math.abs(moved.getY()) > fenceOther) {
      abort("the robot left its space. Check the space around it before trying again.");
    }

    double volts = 0.0;
    double rps = 0.0;
    for (TalonFX motor : driveMotors) {
      volts += Math.abs(motor.getMotorVoltage().getValueAsDouble()) / 4.0;
      rps += Math.abs(motor.getVelocity().getValueAsDouble()) / 4.0;
    }
    if (volts > 1.2 && rps < 1.0) {
      if (Double.isNaN(blockedSince)) {
        blockedSince = now();
      } else if (now() - blockedSince > 0.2) {
        abort("something is blocking the robot.");
      }
    } else {
      blockedSince = Double.NaN;
    }
  }

  private Command faceStart(Test test) {
    if (test == Test.WHEEL_SLIP || test == Test.CHOREO_PATH) {
      return Commands.none();
    }
    return Commands.sequence(
        swerve
            .run(
                () -> {
                  double turn = MathUtil.clamp(4.0 * startAngleError(), -2.5, 2.5);
                  driveRobot(0, 0, turn + Math.copySign(0.1, turn));
                })
            .until(() -> Math.abs(startAngleError()) < Math.toRadians(1.5))
            .withTimeout(3.0),
        coast(0.15));
  }

  private double startAngleError() {
    return MathUtil.angleModulus(startYaw - yawRad());
  }

  private Command build(Test test) {
    return switch (test) {
      case DRIVE_SYSID -> sysIdTest(false);
      case ROTATION_SYSID -> sysIdTest(true);
      case FULL_POWER -> fullPowerTest();
      case DRIVE_KP -> driveKpTest();
      case PATH_KP -> withTunedGains(pathKpTest());
      case WHEEL_SLIP -> wheelSlipTest();
      case LIMELIGHT -> withTunedGains(limelightTest());
      case CHOREO_PATH -> withTunedGains(choreoPathTest());
    };
  }

  private void finish(Test test) {
    if (abortReason != null) {
      return;
    }
    Preferences.setBoolean(KEY + "Done/" + test.name(), true);
    publishResults();
  }

  private Command takeControl() {
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              orca.setWantedState(Orca.WantedState.SYS_ID_TRANSLATION);
              if (RobotController.getBatteryVoltage() < 12.2) {
                DriverStation.reportWarning(
                    "[ChoreoTuner] Battery is low. Use a charged one for good numbers.", false);
              }
            }),
        Commands.waitUntil(() -> swerve.getWantedState() == Swerve.WantedState.SYS_ID_TRANSLATION)
            .withTimeout(1.0),
        Commands.waitSeconds(0.1),
        Commands.runOnce(
            () -> {
              if (swerve.getWantedState() != Swerve.WantedState.SYS_ID_TRANSLATION) {
                abort("could not take control of the swerve from Orca.");
              }
            }));
  }

  private void abort(String reason) {
    if (abortReason == null) {
      abortReason = reason;
    }
  }

  private Command sysIdTest(boolean spin) {
    String name = spin ? "Rotation" : "Drive";
    SysIdRoutine routine =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(SYSID_RAMP_VOLTS_PER_SEC).per(Second),
                Volts.of(SYSID_STEP_VOLTS),
                Seconds.of(SYSID_MAX_SECONDS),
                state -> Logger.recordOutput(KEY + "SysId/" + name + "State", state.toString())),
            new SysIdRoutine.Mechanism(
                volts -> applyVolts(spin, volts.in(Volts)), null, swerve, name));

    List<Run> runs = new ArrayList<>();
    boolean[] again = new boolean[1];
    return Commands.sequence(
        aim(spin),
        sysIdPass(routine, spin, runs),
        Commands.runOnce(() -> again[0] = !isGoodFit(runs)),
        Commands.defer(() -> sysIdPass(routine, spin, runs), Set.of(swerve)).onlyIf(() -> again[0]),
        Commands.runOnce(() -> analyzeSysId(runs, spin)));
  }

  private Command sysIdPass(SysIdRoutine routine, boolean spin, List<Run> runs) {
    List<Command> steps = new ArrayList<>();
    steps.add(sysIdRun(routine.quasistatic(Direction.kForward), spin, false, 1, runs));
    steps.add(coast(0.5));
    steps.add(sysIdRun(routine.quasistatic(Direction.kReverse), spin, false, -1, runs));
    steps.add(coast(0.5));
    for (int i = 0; i < SYSID_STEP_REPEATS; i++) {
      steps.add(sysIdRun(routine.dynamic(Direction.kForward), spin, true, 1, runs));
      steps.add(coast(0.35));
      steps.add(sysIdRun(routine.dynamic(Direction.kReverse), spin, true, -1, runs));
      steps.add(coast(0.35));
    }
    return Commands.sequence(steps.toArray(new Command[0]));
  }

  private static boolean isGoodFit(List<Run> runs) {
    Fit fit = fitFeedforward(runs);
    return fit != null && fit.kA > 0 && fit.r2 > 0.98 && disagreement(runs) < 0.08;
  }

  private static double disagreement(List<Run> runs) {
    Fit ahead = fitFeedforward(runs.stream().filter(run -> run.direction > 0).toList());
    Fit back = fitFeedforward(runs.stream().filter(run -> run.direction < 0).toList());
    if (ahead == null || back == null) {
      return 1.0;
    }
    return Math.abs(ahead.kA - back.kA) / Math.abs(ahead.kA + back.kA);
  }

  private Command sysIdRun(
      Command sysId, boolean spin, boolean dynamic, int direction, List<Run> runs) {
    Run run = new Run(direction, dynamic);
    double limit = spin ? SYSID_MAX_SPIN_RAD : 0.65 * spaceMeters();
    Command limited =
        sysId.until(
            () -> {
              if (run.samples.isEmpty()) {
                return false;
              }
              Sample first = run.samples.get(0);
              Sample last = run.samples.get(run.samples.size() - 1);
              double moved =
                  spin
                      ? Math.abs(last.yaw - first.yaw)
                      : Math.abs(last.rotations - first.rotations) * metersPerMotorRotation();
              return moved >= limit;
            });
    if (dynamic) {
      limited = limited.withTimeout(SYSID_STEP_SECONDS);
    }
    return Commands.deadline(limited, Commands.run(() -> run.samples.add(sample())))
        .beforeStarting(() -> runs.add(run));
  }

  private void analyzeSysId(List<Run> runs, boolean spin) {
    Fit fit = fitFeedforward(runs);
    String name = spin ? "rotation" : "drive";
    if (fit == null || fit.kV <= 0 || fit.kA <= 0 || fit.r2 < 0.9) {
      abort(
          "the "
              + name
              + " SysId data did not fit a motor model"
              + (fit == null ? "." : String.format(" (R^2 = %.3f).", fit.r2))
              + " Check for a dragging wheel, then run it again.");
      return;
    }
    double kv12 = 12.0 / fit.kV;
    if (kv12 < 50 || kv12 > 140) {
      abort(String.format("kV %.4f is not believable for a drive motor.", fit.kV));
      return;
    }

    if (!spin) {
      save("DriveKs", Math.max(0.0, fit.kS));
      save("DriveKv", fit.kV);
      save("DriveKa", fit.kA);
      save("DriveR2", fit.r2);
      save("DriveError", disagreement(runs));
      return;
    }

    double wheelMeters = 0.0;
    double gyroMeters = 0.0;
    double turned = 0.0;
    for (Run run : runs) {
      Sample first = run.samples.get(0);
      Sample last = run.samples.get(run.samples.size() - 1);
      wheelMeters += Math.abs(last.rotations - first.rotations) * metersPerMotorRotation();
      gyroMeters += Math.abs(last.yaw - first.yaw) * BASE_RADIUS;
      turned += run.direction * (last.yaw - first.yaw) * BASE_RADIUS;
    }
    if (turned < 0.25 * wheelMeters) {
      abort("the gyro did not turn with the robot. Check the Pigeon and how it is mounted.");
      return;
    }
    if (Math.abs(wheelMeters - gyroMeters) > 0.08 * gyroMeters) {
      abort(
          String.format(
              "the wheels and gyro disagree. This robot spins as if its wheel radius were %.2f in,"
                  + " not %.2f in. Check GEARING, WHEEL_RADIUS_INCHES and module positions, or"
                  + " clean the wheels if they slipped.",
              WHEEL_RADIUS_INCHES * gyroMeters / wheelMeters, WHEEL_RADIUS_INCHES));
      return;
    }
    save("SpinKa", fit.kA);
    save("SpinKv", fit.kV);
    save("SpinR2", fit.r2);
    save("SpinError", disagreement(runs));
  }

  private Command fullPowerTest() {
    List<Sample> log = new ArrayList<>();
    List<double[]> imu = new ArrayList<>();
    double[] rest = new double[3];
    double[] speed = new double[1];
    boolean[] braking = new boolean[1];
    boolean[] topped = new boolean[1];
    double[] last = new double[1];
    double room = spaceMeters();
    if (!isDone(Test.DRIVE_SYSID)) {
      return Commands.runOnce(() -> abort("run test 1 first. This test uses its numbers."));
    }

    Command launch =
        new FunctionalCommand(
            () -> {
              log.clear();
              imu.clear();
              braking[0] = false;
              last[0] = now();
            },
            () -> {
              double time = now();
              double dt = time - last[0];
              last[0] = time;
              Sample s = sample();
              double v = s.rps * metersPerMotorRotation();
              if (!braking[0]) {
                log.add(s);
                imu.add(new double[] {accelerationG(true), accelerationG(false)});
                double moved = (s.rotations - log.get(0).rotations) * metersPerMotorRotation();
                double stopping = v * v / (2.0 * BRAKE_MPS2) + 0.1 * v;
                topped[0] = atTopSpeed(log);
                braking[0] = moved + stopping >= room || topped[0];
                speed[0] = v;
              }
              if (braking[0]) {
                speed[0] = Math.max(0.0, speed[0] - BRAKE_MPS2 * dt);
                driveRobot(speed[0], 0, 0);
              } else {
                applyVolts(false, 12.0);
              }
            },
            interrupted -> stop(),
            () -> braking[0] && speed[0] <= 0.0 && Math.abs(sample().rps) < 1.0,
            swerve);

    return Commands.sequence(
            Commands.runOnce(() -> setAccelerometerRate(100)),
            aim(false),
            swerve
                .run(
                    () -> {
                      applyVolts(false, 0.0);
                      rest[0] += accelerationG(true);
                      rest[1] += accelerationG(false);
                      rest[2]++;
                    })
                .withTimeout(0.3),
            launch.withTimeout(6.0),
            coast(0.3),
            Commands.defer(() -> driveBack(log), Set.of(swerve)),
            coast(0.2),
            Commands.runOnce(() -> analyzeFullPower(log, topped[0], imu, rest)))
        .finallyDo(interrupted -> setAccelerometerRate(0));
  }

  private void setAccelerometerRate(double hertz) {
    io.getPigeon2().getAccelerationX().setUpdateFrequency(hertz);
    io.getPigeon2().getAccelerationY().setUpdateFrequency(hertz);
  }

  private double accelerationG(boolean x) {
    return x
        ? io.getPigeon2().getAccelerationX().getValueAsDouble()
        : io.getPigeon2().getAccelerationY().getValueAsDouble();
  }

  private boolean atTopSpeed(List<Sample> log) {
    int n = log.size();
    return n > 30
        && log.get(n - 1).rps > 20.0
        && log.get(n - 1).rps - log.get(n - 11).rps < 0.01 * log.get(n - 1).rps;
  }

  private Command driveBack(List<Sample> log) {
    double home = log.get(0).rotations;
    return swerve
        .run(
            () -> {
              double left = (sample().rotations - home) * metersPerMotorRotation();
              double v = Math.min(RETURN_MPS, Math.sqrt(2.0 * 1.0 * Math.max(0.0, left)));
              driveRobot(-Math.max(0.1, v), 0, 0);
            })
        .until(() -> (sample().rotations - home) * metersPerMotorRotation() < 0.03)
        .withTimeout(spaceMeters() / RETURN_MPS + 4.0);
  }

  private void analyzeFullPower(
      List<Sample> wheelLog, boolean topped, List<double[]> imu, double[] rest) {
    List<Sample> log = measureGrip(wheelLog, imu, rest);
    double top = 0.0;
    for (Sample s : log) {
      top = Math.max(top, s.rps);
    }
    double start = 0.05 * top;
    double end = 0.95 * top;
    double measured = crossingTime(log, end) - crossingTime(log, start);
    if (top < 6.0 || !(measured > 0.0)) {
      abort("the robot barely moved in the full power burst. Give it more space.");
      return;
    }
    CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
    if (!driveMotors.get(0).getConfigurator().refresh(limits).isOK()) {
      abort("could not read the drive motor current limits.");
      return;
    }
    double goal = 0.8 * 12.0 / load("DriveKv");
    if (topped) {
      goal = Math.min(goal, end);
    }
    double robotVsModel = MathUtil.clamp(launchTime(start, end, limits) / measured, 0.3, 1.1);
    save("TopRps", topped ? top : Double.MAX_VALUE);
    save("LaunchRps2", (goal - start) / launchTime(start, goal, limits) * robotVsModel);
    save("LaunchMatch", robotVsModel);
  }

  private List<Sample> measureGrip(List<Sample> log, List<double[]> imu, double[] rest) {
    double x = 0.0;
    double y = 0.0;
    int early = Math.min(12, imu.size());
    for (double[] g : imu.subList(0, early)) {
      x += g[0] - rest[0] / Math.max(1.0, rest[2]);
      y += g[1] - rest[1] / Math.max(1.0, rest[2]);
    }
    double size = Math.hypot(x, y);
    save("GripCof", 0.0);
    save("GripSlipped", 0.0);
    if (rest[2] < 5 || early < 5 || size / early < 0.1) {
      return log;
    }

    double speed = 0.0;
    double peak = 0.0;
    double gap = 0.0;
    double[] g = new double[imu.size()];
    List<Sample> ground = new ArrayList<>();
    for (int i = 0; i < imu.size(); i++) {
      g[i] =
          ((imu.get(i)[0] - rest[0] / rest[2]) * x + (imu.get(i)[1] - rest[1] / rest[2]) * y)
              / size;
      Sample s = log.get(i);
      if (i > 0) {
        speed += 0.5 * (g[i] + g[i - 1]) * GRAVITY * Math.max(0.0, s.time - log.get(i - 1).time);
      }
      if (i >= 4) {
        peak = Math.max(peak, (g[i] + g[i - 1] + g[i - 2] + g[i - 3] + g[i - 4]) / 5.0);
      }
      gap = Math.max(gap, s.rps * metersPerMotorRotation() - speed);
      ground.add(
          new Sample(
              s.time,
              s.rotations,
              Math.min(s.rps, speed / metersPerMotorRotation()),
              s.volts,
              s.amps,
              s.yaw));
    }
    boolean slipped = gap > 0.35;
    save("GripCof", peak);
    save("GripSlipped", slipped ? 1.0 : 0.0);
    return slipped ? ground : log;
  }

  private double launchTime(double fromRps, double toRps, CurrentLimitsConfigs limits) {
    double stator = limits.StatorCurrentLimitEnable ? limits.StatorCurrentLimit : 400.0;
    double supply = limits.SupplyCurrentLimitEnable ? limits.SupplyCurrentLimit : 400.0;
    double kS = load("DriveKs");
    double kV = load("DriveKv");
    double kA = load("DriveKa");
    double time = 0.0;
    double drawn = 0.0;
    for (double rps = fromRps; rps < toRps && time < 10.0; ) {
      double battery = 12.6 - 0.018 * 4.0 * drawn;
      double backEmf = kV * rps;
      double amps = Math.min((battery - backEmf) / MOTOR_OHMS, stator);
      if ((amps * MOTOR_OHMS + backEmf) * amps > supply * battery) {
        amps =
            (-backEmf + Math.sqrt(backEmf * backEmf + 4.0 * MOTOR_OHMS * supply * battery))
                / (2.0 * MOTOR_OHMS);
      }
      drawn = (amps * MOTOR_OHMS + backEmf) * amps / battery;
      rps += Math.max(1.0, (amps * MOTOR_OHMS - kS) / kA) * 0.001;
      time += 0.001;
    }
    return time;
  }

  private final Slot0Configs[] originalGains = new Slot0Configs[4];

  private static boolean works(BooleanSupplier attempt) {
    return attempt.getAsBoolean() || attempt.getAsBoolean() || attempt.getAsBoolean();
  }

  private void loadGains(double kP) {
    for (int i = 0; i < 4; i++) {
      var configurator = driveMotors.get(i).getConfigurator();
      if (originalGains[i] == null) {
        Slot0Configs original = new Slot0Configs();
        if (!works(() -> configurator.refresh(original).isOK())) {
          abort("could not read the drive motor gains.");
          return;
        }
        originalGains[i] = original;
      }
      Slot0Configs gains = new Slot0Configs();
      if (!works(() -> configurator.refresh(gains).isOK())) {
        abort("could not read the drive motor gains.");
        return;
      }
      gains.kP = kP;
      gains.kS = load("DriveKs");
      gains.kV = load("DriveKv");
      gains.kA = load("DriveKa");
      if (!works(() -> configurator.apply(gains).isOK())) {
        abort("could not change the drive motor gains.");
        return;
      }
    }
  }

  private void restoreGains() {
    for (int i = 0; i < 4; i++) {
      boolean restored = originalGains[i] == null;
      for (int attempt = 0; attempt < 3 && !restored; attempt++) {
        restored = driveMotors.get(i).getConfigurator().apply(originalGains[i]).isOK();
      }
      if (restored) {
        originalGains[i] = null;
      } else {
        DriverStation.reportError(
            "[ChoreoTuner] Could not restore the "
                + SwerveConstants.MODULE_NAMES[i]
                + " drive gains. RESTART ROBOT CODE before driving.",
            false);
      }
    }
  }

  private Command withTunedGains(Command test) {
    return Commands.sequence(
            Commands.runOnce(
                () -> {
                  if (isDone(Test.DRIVE_SYSID)) {
                    loadGains(driveKp());
                  }
                }),
            coast(0.1),
            test)
        .finallyDo(interrupted -> restoreGains());
  }

  private Command driveKpTest() {
    if (!isDone(Test.DRIVE_SYSID)) {
      return Commands.runOnce(() -> abort("run test 1 first. This test uses its numbers."));
    }
    List<double[]> tried = new ArrayList<>();
    boolean[] tooHigh = new boolean[1];
    List<Command> steps = new ArrayList<>();
    steps.add(aim(false));
    for (double kP : DRIVE_KP_LADDER) {
      double[] score = new double[2];
      steps.add(
          Commands.sequence(
                  Commands.runOnce(() -> loadGains(kP)),
                  coast(0.15),
                  speedStep(1.0, score),
                  coast(0.25),
                  speedStep(-1.0, score),
                  coast(0.1),
                  Commands.runOnce(
                      () -> {
                        Logger.recordOutput(KEY + "Kp/DriveTried", kP);
                        Logger.recordOutput(KEY + "Kp/DriveError", score[0]);
                        Logger.recordOutput(KEY + "Kp/DriveOvershoot", score[1]);
                        if (score[1] > 0.10) {
                          tooHigh[0] = true;
                        } else {
                          tried.add(new double[] {kP, score[0]});
                        }
                      }))
              .unless(() -> tooHigh[0]));
    }
    steps.add(
        Commands.runOnce(
            () -> {
              if (tried.isEmpty()) {
                abort("the drive motors overshot at every kP. Redo test 1.");
                return;
              }
              double least = tried.stream().mapToDouble(t -> t[1]).min().orElseThrow();

              for (double[] t : tried) {
                if (t[1] <= 1.08 * least) {
                  save("DriveKp", t[0]);
                  return;
                }
              }
            }));
    return Commands.sequence(steps.toArray(new Command[0]))
        .finallyDo(interrupted -> restoreGains());
  }

  private Command speedStep(double direction, double[] score) {
    double goal = direction * DRIVE_STEP_MPS;
    double[] start = new double[1];
    double[] last = new double[1];
    List<Double> late = new ArrayList<>();
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              start[0] = now();
              last[0] = now();
            }),
        swerve
            .run(
                () -> {
                  double time = now();
                  double speed = sample().rps * metersPerMotorRotation();
                  double error = (goal - speed) * direction / DRIVE_STEP_MPS;
                  score[0] += Math.abs(error) * (time - last[0]);
                  if (time - start[0] > 0.06) {
                    score[1] = Math.max(score[1], -error);
                  }
                  if (time - start[0] > 0.6 * DRIVE_STEP_SECONDS) {
                    late.add(speed / DRIVE_STEP_MPS);
                  }
                  last[0] = time;
                  driveRobot(goal, 0, 0);
                })
            .withTimeout(DRIVE_STEP_SECONDS),
        Commands.runOnce(
            () -> {
              double high = late.stream().mapToDouble(x -> x).max().orElse(0.0);
              double low = late.stream().mapToDouble(x -> x).min().orElse(0.0);
              score[1] = Math.max(score[1], high - low - 0.04);
            }));
  }

  private Command pathKpTest() {
    double[] translationLag = new double[1];
    double[] headingLag = new double[1];
    return Commands.sequence(
        aim(false),
        lagRun(false, 1.0, translationLag),
        coast(0.4),
        lagRun(false, -1.0, translationLag),
        coast(0.4),
        Commands.defer(() -> kpLadder(false, translationLag[0] / 2.0), Set.of(swerve)),
        coast(0.3),
        lagRun(true, 1.0, headingLag),
        coast(0.4),
        lagRun(true, -1.0, headingLag),
        coast(0.4),
        Commands.defer(() -> kpLadder(true, headingLag[0] / 2.0), Set.of(swerve)),
        coast(0.3),
        Commands.defer(this::compareFeedforward, Set.of(swerve)));
  }

  private Command lagRun(boolean heading, double direction, double[] sum) {
    double speed = direction * (heading ? 2.0 : 1.0);
    AxisTracker axis = new AxisTracker(heading);
    List<double[]> log = new ArrayList<>();
    double[] startYaw = new double[1];
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              axis.start();
              startYaw[0] = yawRad();
              log.clear();
            }),
        swerve
            .run(
                () -> {
                  log.add(new double[] {now(), axis.position()});
                  if (heading) {
                    driveRobot(0, 0, speed);
                  } else {
                    driveRobot(speed, 0, 0);
                  }
                })
            .withTimeout(0.9),
        Commands.runOnce(
            () -> {
              int n = log.size();
              double[] end = log.get(n - 1);
              double[] mid = log.get(Math.max(0, n - 13));
              double measured = (end[1] - mid[1]) / (end[0] - mid[0]);
              if (n < 20 || measured / speed < 0.5) {
                abort("the robot did not follow a simple speed command. Check drive kV and kP.");
                return;
              }
              double lag = (end[0] - log.get(0)[0]) - (end[1] - log.get(0)[1]) / measured;
              sum[0] += MathUtil.clamp(lag, 0.02, 0.4);
            }));
  }

  private Command compareFeedforward() {
    double accel =
        isDone(Test.FULL_POWER)
            ? Math.min(6.0, choreoMaxTorque() * 4.0 * GEARING / (CONFIG_RADIUS * massKg()))
            : 4.0;
    double distance = Math.min(1.2, 0.6 * spaceMeters());
    double[] without = new double[2];
    double[] with = new double[2];
    return Commands.sequence(
        quickMove(distance, accel, false, without),
        coast(0.4),
        quickMove(distance, accel, true, with),
        coast(0.2),
        Commands.runOnce(
            () -> {
              double off = Math.sqrt(without[0] / without[1]);
              double on = Math.sqrt(with[0] / with[1]);
              save("ErrorWithoutForce", off);
              save("ErrorWithForce", on);
              save("UseForce", on < 0.85 * off ? 1.0 : 0.0);
            }));
  }

  private Command quickMove(double distance, double accel, boolean force, double[] score) {
    AxisTracker axis = new AxisTracker(false);
    double leg = 2.0 * Math.sqrt(distance / accel);
    double[] start = new double[1];
    return Commands.sequence(
        Commands.runOnce(
            () -> {
              axis.start();
              start[0] = now();
            }),
        swerve
            .run(
                () -> {
                  double time = Math.min(now() - start[0], 2.0 * leg);
                  boolean back = time > leg;
                  double t = back ? time - leg : time;
                  boolean slowing = t > leg / 2.0;
                  double left = leg - t;
                  double x = slowing ? distance - 0.5 * accel * left * left : 0.5 * accel * t * t;
                  double v = slowing ? accel * left : accel * t;
                  double a = slowing ? -accel : accel;
                  double sign = back ? -1.0 : 1.0;
                  double error = (back ? distance - x : x) - axis.position();
                  score[0] += error * error;
                  score[1]++;
                  double newtons = force && time < 2.0 * leg ? sign * a * massKg() / 4.0 : 0.0;
                  driveRobot(
                      sign * v
                          + MathUtil.clamp(
                              load("TranslationKp") * error,
                              -MAX_CORRECTION_MPS,
                              MAX_CORRECTION_MPS),
                      0,
                      0,
                      new double[] {newtons, newtons, newtons, newtons},
                      new double[4]);
                })
            .withTimeout(2.0 * leg + 0.1));
  }

  private Command kpLadder(boolean heading, double lag) {
    double base = 1.0 / (4.0 * (lag + 0.01));
    String name = heading ? "Heading" : "Translation";
    double step = heading ? Math.toRadians(30.0) : 0.3;
    double cap = heading ? MAX_CORRECTION_RAD_PER_SEC : MAX_CORRECTION_MPS;
    AxisTracker axis = new AxisTracker(heading);
    double[] best = {Double.NaN};
    boolean[] failed = new boolean[1];

    List<Command> steps = new ArrayList<>();
    steps.add(Commands.runOnce(axis::start));
    for (int i = 0; i < KP_LADDER.length; i++) {
      double kp = Math.min(KP_LIMIT, base * KP_LADDER[i]);
      if (i > 0 && kp <= Math.min(KP_LIMIT, base * KP_LADDER[i - 1])) {
        break;
      }
      double from = i % 2 == 0 ? 0.0 : step;
      double to = step - from;
      double[] overshoot = new double[1];
      steps.add(
          Commands.sequence(
                  Commands.runOnce(() -> overshoot[0] = 0.0),
                  swerve
                      .run(
                          () -> {
                            double position = axis.position();
                            overshoot[0] = Math.max(overshoot[0], (position - to) / (to - from));
                            axis.drive(MathUtil.clamp(kp * (to - position), -cap, cap));
                          })
                      .withTimeout(1.1),
                  Commands.runOnce(
                      () -> {
                        Logger.recordOutput(KEY + "Kp/" + name + "Tried", kp);
                        Logger.recordOutput(KEY + "Kp/" + name + "Overshoot", overshoot[0]);
                        if (overshoot[0] > KP_MAX_OVERSHOOT) {
                          failed[0] = true;
                        } else {
                          best[0] = kp;
                        }
                      }))
              .unless(() -> failed[0]));
    }

    steps.add(
        swerve
            .run(() -> axis.drive(MathUtil.clamp(0.6 * base * -axis.position(), -cap, cap)))
            .withTimeout(1.1));
    steps.add(
        Commands.runOnce(
            () -> {
              save(name + "Lag", lag);

              save(name + "Kp", Double.isNaN(best[0]) ? 0.4 * base : KP_BACKOFF * best[0]);
              if (Double.isNaN(best[0])) {
                DriverStation.reportWarning(
                    "[ChoreoTuner] " + name + " overshot at every kP. Fix the drive gains first.",
                    false);
              }
            }));
    return Commands.sequence(steps.toArray(new Command[0]));
  }

  private Command wheelSlipTest() {
    CurrentLimitsConfigs[] saved = new CurrentLimitsConfigs[4];
    double[] volts = new double[1];
    double[] last = new double[1];
    double[] peakAmps = new double[1];
    int[] slippingLoops = new int[1];
    boolean[] slipped = new boolean[1];
    double[] start = new double[1];

    Command push =
        new FunctionalCommand(
            () -> {
              volts[0] = 1.0;
              last[0] = now();
              peakAmps[0] = 0.0;
              slippingLoops[0] = 0;
              slipped[0] = false;
              start[0] = sample().rotations;
            },
            () -> {
              double time = now();
              volts[0] += SLIP_RAMP_VOLTS_PER_SEC * (time - last[0]);
              last[0] = time;
              applyVolts(false, volts[0]);

              double fastest = 0.0;
              for (TalonFX motor : driveMotors) {
                fastest = Math.max(fastest, Math.abs(motor.getVelocity().getValueAsDouble()));
              }
              Sample s = sample();
              if (fastest > SLIP_MOTOR_RPS) {
                slippingLoops[0]++;
              } else {
                slippingLoops[0] = 0;
                peakAmps[0] = Math.max(peakAmps[0], s.amps);
              }
              slipped[0] = slippingLoops[0] >= 3;
            },
            interrupted -> stop(),
            () -> slipped[0] || peakAmps[0] >= SLIP_MAX_AMPS - 4.0 || volts[0] >= SLIP_MAX_VOLTS,
            swerve);

    return Commands.sequence(
            aim(false),
            Commands.runOnce(() -> raiseDriveCurrentLimits(saved)),
            swerve.run(() -> applyVolts(false, 1.0)).withTimeout(0.7),
            push.withTimeout(8.0),
            Commands.runOnce(
                () -> {
                  double cof = coefficientOfFriction(peakAmps[0]);
                  if (cof < 0.6) {
                    abort(
                        String.format(
                            "the wheels moved at only %.0f A. The front bumper has to be flat"
                                + " against a wall that cannot move.",
                            peakAmps[0]));
                    return;
                  }
                  save("SlipAmps", peakAmps[0]);
                  save("SlipReached", slipped[0] ? 1.0 : 0.0);
                }))
        .finallyDo(
            interrupted -> {
              stop();
              restoreDriveCurrentLimits(saved);
            });
  }

  private void raiseDriveCurrentLimits(CurrentLimitsConfigs[] saved) {
    for (int i = 0; i < 4; i++) {
      CurrentLimitsConfigs original = new CurrentLimitsConfigs();
      CurrentLimitsConfigs raised = new CurrentLimitsConfigs();
      var configurator = driveMotors.get(i).getConfigurator();
      if (!works(() -> configurator.refresh(original).isOK())
          || !works(() -> configurator.refresh(raised).isOK())) {
        abort("could not read the drive motor current limits.");
        return;
      }
      saved[i] = original;
      raised.StatorCurrentLimit = SLIP_MAX_AMPS;
      raised.StatorCurrentLimitEnable = true;
      if (!works(() -> configurator.apply(raised).isOK())) {
        abort("could not change the drive motor current limits.");
        return;
      }
    }
  }

  private void restoreDriveCurrentLimits(CurrentLimitsConfigs[] saved) {
    for (int i = 0; i < 4; i++) {
      if (saved[i] == null) {
        continue;
      }
      boolean restored = false;
      for (int attempt = 0; attempt < 3 && !restored; attempt++) {
        restored = driveMotors.get(i).getConfigurator().apply(saved[i]).isOK();
      }
      saved[i] = null;
      if (!restored) {
        DriverStation.reportError(
            "[ChoreoTuner] Could not restore the "
                + SwerveConstants.MODULE_NAMES[i]
                + " drive current limit. RESTART ROBOT CODE before driving.",
            false);
      }
    }
  }

  private Command limelightTest() {
    List<double[]> seeds = new ArrayList<>();
    List<double[]> path = new ArrayList<>();
    List<VisionFrame> frames = new ArrayList<>();
    Pose2d[] home = new Pose2d[1];
    return Commands.sequence(
        coast(0.3),
        Commands.runOnce(vision::clear),
        coast(1.5),
        Commands.runOnce(
            () -> {
              for (VisionFrame frame : vision.recentMegaTag1) {
                if (frame.tags > 0) {
                  seeds.add(new double[] {frame.x, frame.y, frame.yaw});
                }
              }

              fenceOn = false;
              home[0] = seedPose(seeds);
            }),
        coast(0.6),
        Commands.runOnce(
            () -> {
              if (home[0] == null) {
                return;
              }
              Pose2d pose = io.getState().Pose;
              if (pose.getTranslation().getDistance(home[0].getTranslation()) > 0.3) {
                abort("the robot's position did not reset. Make sure it is sitting still.");
                return;
              }
              home[0] = pose;
              fenceOrigin = pose;
              fenceOn = true;
            }),
        Commands.runOnce(vision::clear),
        Commands.deadline(
            Commands.sequence(
                coast(1.0),
                glide(home, 0.6, 0.0, 0.0),
                glide(home, 0.0, 0.0, 0.0),
                glide(home, 0.0, 0.45, 0.0),
                glide(home, 0.0, 0.0, 0.0),
                glide(home, 0.0, 0.0, Math.toRadians(20)),
                glide(home, 0.0, 0.0, Math.toRadians(-20)),
                glide(home, 0.6, 0.0, 0.0),
                glide(home, 0.0, 0.0, 0.0),
                coast(0.4)),
            Commands.run(
                () -> {
                  Pose2d pose = io.getState().Pose;
                  path.add(
                      new double[] {
                        now(), pose.getX(), pose.getY(), pose.getRotation().getRadians()
                      });
                })),
        Commands.runOnce(
            () -> {
              frames.addAll(vision.recentMegaTag2);
              analyzeLimelight(path, frames);
            }));
  }

  private Pose2d seedPose(List<double[]> seeds) {
    if (seeds.size() < 10) {
      abort(
          "no Limelight sees an AprilTag. Point a camera at a tag 5 to 10 ft away. The tag has to"
              + " be on the field map loaded in the Limelight. To skip this, pick Redo 7.");
      return null;
    }
    double x = 0.0;
    double y = 0.0;
    double sin = 0.0;
    double cos = 0.0;
    for (double[] seed : seeds) {
      x += seed[0] / seeds.size();
      y += seed[1] / seeds.size();
      sin += Math.sin(seed[2]);
      cos += Math.cos(seed[2]);
    }
    double yaw = Math.atan2(sin, cos);
    double spread = 0.0;
    for (double[] seed : seeds) {
      double error = MathUtil.angleModulus(seed[2] - yaw);
      spread += error * error / seeds.size();
    }
    if (Math.sqrt(spread) > Math.toRadians(4.0)) {
      abort("the Limelight heading is jumping around. Move closer, or put two tags in view.");
      return null;
    }
    Pose2d start = new Pose2d(x, y, new Rotation2d(yaw));
    io.resetPose(start);
    return start;
  }

  private Command glide(Pose2d[] home, double forward, double left, double turn) {
    Pose2d[] from = new Pose2d[1];
    double[] start = new double[1];
    double seconds = 1.6;
    return swerve
        .run(
            () -> {
              Pose2d pose = io.getState().Pose;
              double t = MathUtil.clamp((now() - start[0]) / seconds, 0.0, 1.0);
              double blend = t * t * (3.0 - 2.0 * t);
              double rate = 6.0 * t * (1.0 - t) / seconds;
              Translation2d goal =
                  home[0]
                      .getTranslation()
                      .plus(new Translation2d(forward, left).rotateBy(home[0].getRotation()));
              Translation2d move = goal.minus(from[0].getTranslation());
              Rotation2d goalYaw = home[0].getRotation().plus(Rotation2d.fromRadians(turn));
              double spin = goalYaw.minus(from[0].getRotation()).getRadians();
              Translation2d error =
                  from[0].getTranslation().plus(move.times(blend)).minus(pose.getTranslation());
              double yawError =
                  from[0]
                      .getRotation()
                      .plus(Rotation2d.fromRadians(spin * blend))
                      .minus(pose.getRotation())
                      .getRadians();
              ChassisSpeeds speeds =
                  ChassisSpeeds.fromFieldRelativeSpeeds(
                      move.getX() * rate + 3.0 * error.getX(),
                      move.getY() * rate + 3.0 * error.getY(),
                      spin * rate + 3.0 * yawError,
                      pose.getRotation());
              driveRobot(
                  speeds.vxMetersPerSecond, speeds.vyMetersPerSecond, speeds.omegaRadiansPerSecond);
            })
        .beforeStarting(
            () -> {
              from[0] = io.getState().Pose;
              start[0] = now();
            })
        .withTimeout(seconds + 0.15);
  }

  private void analyzeLimelight(List<double[]> path, List<VisionFrame> frames) {
    double worstBase = 0.0;
    int good = 0;
    for (int camera = 0; camera < LIMELIGHTS.length; camera++) {
      int index = camera;
      List<VisionFrame> mine =
          frames.stream().filter(frame -> frame.camera == index && frame.tags > 0).toList();
      save("Cam" + camera + "Frames", mine.size());
      save("Cam" + camera + "Rms", Double.NaN);
      if (mine.size() < 60) {
        continue;
      }
      double[] best = null;
      double noise = Double.POSITIVE_INFINITY;
      for (int ms = -40; ms <= 100; ms += 2) {
        double[] fit = fitCamera(path, mine, ms / 1000.0);
        noise = fit == null ? noise : Math.min(noise, fit[6]);
      }
      double bestScore = Double.POSITIVE_INFINITY;
      for (int ms = -40; ms <= 100; ms += 2) {
        double[] fit = fitCamera(path, mine, ms / 1000.0);
        if (fit == null) {
          continue;
        }

        double misfit = fit[6] / Math.max(0.002, noise);
        double score = 2.0 * mine.size() * misfit * misfit + Math.pow(ms / 15.0, 2);
        if (score < bestScore) {
          bestScore = score;
          best = fit;
          save("Cam" + camera + "Latency", ms / 1000.0);
        }
      }
      if (best == null || best[6] > 0.25) {
        continue;
      }
      double offset = Math.hypot(best[4], best[5]);
      double scale = Math.hypot(best[2], best[3]);
      save("Cam" + camera + "Forward", best[4]);
      save("Cam" + camera + "Left", best[5]);
      save("Cam" + camera + "Yaw", Math.atan2(best[3], best[2]));
      save("Cam" + camera + "Scale", scale);
      save("Cam" + camera + "Rms", best[6]);

      double weight = 0.0;
      for (VisionFrame frame : mine) {
        weight += frame.distance * frame.distance / Math.sqrt(frame.tags) / mine.size();
      }
      worstBase = Math.max(worstBase, Math.hypot(best[6], offset) / Math.max(0.3, weight));
      good++;
    }
    if (good == 0) {
      abort(
          "no Limelight kept a tag in view for the whole test, or its pose did not match the"
              + " robot's movement. Check the tag, the field map and the camera position.");
      return;
    }
    save("VisionBase", MathUtil.clamp(worstBase, 0.01, 0.5));
  }

  static double[] fitCamera(List<double[]> path, List<VisionFrame> frames, double latency) {
    int n = 8;
    double[][] m = new double[n][n + 1];
    List<double[][]> rows = new ArrayList<>();
    double x0 = path.get(0)[1];
    double y0 = path.get(0)[2];
    for (VisionFrame frame : frames) {
      double[] o = poseAt(path, frame.time - latency);
      if (o == null) {
        continue;
      }
      double x = o[1] - x0;
      double y = o[2] - y0;
      double cos = Math.cos(o[3]);
      double sin = Math.sin(o[3]);
      double late = MathUtil.angleModulus(frame.yaw - o[3]);
      rows.add(
          new double[][] {
            {1, 0, x, -y, cos, -sin, 0, late, frame.x - x0},
            {0, 1, y, x, sin, cos, -late, 0, frame.y - y0}
          });
    }
    if (rows.size() < 40) {
      return null;
    }
    for (double[][] pair : rows) {
      for (double[] row : pair) {
        for (int i = 0; i < n; i++) {
          for (int j = 0; j <= n; j++) {
            m[i][j] += row[i] * row[j];
          }
        }
      }
    }
    double[] solution = solve(m);
    if (solution == null) {
      return null;
    }
    double sum = 0.0;
    for (double[][] pair : rows) {
      for (double[] row : pair) {
        double error = row[n];
        for (int i = 0; i < n; i++) {
          error -= row[i] * solution[i];
        }
        sum += error * error;
      }
    }
    double[] result = Arrays.copyOf(solution, 7);
    result[6] = Math.sqrt(sum / (2.0 * rows.size()));
    return result;
  }

  private static double[] poseAt(List<double[]> path, double time) {
    for (int i = 1; i < path.size(); i++) {
      double[] a = path.get(i - 1);
      double[] b = path.get(i);
      if (a[0] <= time && time <= b[0] && b[0] > a[0]) {
        double f = (time - a[0]) / (b[0] - a[0]);
        return new double[] {
          time,
          a[1] + f * (b[1] - a[1]),
          a[2] + f * (b[2] - a[2]),
          a[3] + f * MathUtil.angleModulus(b[3] - a[3])
        };
      }
    }
    return null;
  }

  record VisionFrame(
      int camera, double time, double x, double y, double yaw, int tags, double distance) {}

  private class Vision extends SubsystemBase {
    private final List<DoubleArraySubscriber> megaTag1 = new ArrayList<>();
    private final List<DoubleArraySubscriber> megaTag2 = new ArrayList<>();
    private final List<DoubleArrayPublisher> orientation = new ArrayList<>();
    final List<VisionFrame> recentMegaTag1 = new ArrayList<>();
    final List<VisionFrame> recentMegaTag2 = new ArrayList<>();
    private double lastFrameTime = Double.NEGATIVE_INFINITY;
    private double headingError = 0.0;
    private double rejectingSince = Double.NaN;
    private final TimeInterpolatableBuffer<Rotation2d> headings =
        TimeInterpolatableBuffer.createBuffer(1.0);

    Vision() {
      setName("ChoreoTunerVision");
      for (String name : LIMELIGHTS) {
        NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
        megaTag1.add(table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0]));
        megaTag2.add(table.getDoubleArrayTopic("botpose_orb_wpiblue").subscribe(new double[0]));
        orientation.add(table.getDoubleArrayTopic("robot_orientation_set").publish());
      }
    }

    boolean isConnected() {
      return now() - lastFrameTime < 2.0;
    }

    void clear() {
      recentMegaTag1.clear();
      recentMegaTag2.clear();
    }

    @Override
    public void periodic() {
      if (LIMELIGHTS.length == 0) {
        return;
      }
      Pose2d pose = io.getState().Pose;
      headings.addSample(now(), pose.getRotation());
      for (int i = 0; i < LIMELIGHTS.length; i++) {
        orientation.get(i).set(new double[] {pose.getRotation().getDegrees(), 0, 0, 0, 0, 0});
        for (VisionFrame frame : read(i, megaTag1.get(i))) {
          recentMegaTag1.add(frame);
          if (frame.tags >= 2 || (frame.tags == 1 && frame.distance < 2.5)) {
            double error = MathUtil.angleModulus(frame.yaw - pose.getRotation().getRadians());
            headingError += 0.1 * MathUtil.angleModulus(error - headingError);
          }
        }
        for (VisionFrame frame : read(i, megaTag2.get(i))) {
          recentMegaTag2.add(frame);
          if (shouldCorrect() && isBelievable(frame, pose)) {
            correct(frame);
          }
        }
      }

      NetworkTableInstance.getDefault().flush();
      while (recentMegaTag1.size() > 2000) {
        recentMegaTag1.remove(0);
      }
      while (recentMegaTag2.size() > 2000) {
        recentMegaTag2.remove(0);
      }
    }

    private List<VisionFrame> read(int camera, DoubleArraySubscriber subscriber) {
      List<VisionFrame> frames = new ArrayList<>();
      for (TimestampedDoubleArray update : subscriber.readQueue()) {
        double[] v = update.value;
        if (v.length < 11 || !Arrays.stream(v, 0, 11).allMatch(Double::isFinite)) {
          continue;
        }
        lastFrameTime = now();

        frames.add(
            new VisionFrame(
                camera,
                update.timestamp * 1e-6 - v[6] * 1e-3,
                v[0],
                v[1],
                Math.toRadians(v[5]),
                (int) v[7],
                v[9]));
      }
      return frames;
    }

    private boolean shouldCorrect() {
      return CORRECT_POSE_WITH_LIMELIGHT
          && isDone(Test.LIMELIGHT)
          && (runningTest == null || runningTest == Test.CHOREO_PATH);
    }

    private boolean isBelievable(VisionFrame frame, Pose2d pose) {
      double spinRate = Math.abs(io.getPigeon2().getAngularVelocityZWorld().getValueAsDouble());
      if (frame.tags < 1
          || frame.distance > 4.0
          || spinRate > 360.0
          || frame.x < -0.5
          || frame.x > 18.1
          || frame.y < -0.5
          || frame.y > 8.6
          || isUncalibrated(frame.camera)
          || Math.abs(headingError) > Math.toRadians(10.0)) {
        return false;
      }
      if (runningTest != null) {
        return Math.hypot(frame.x - pose.getX(), frame.y - pose.getY()) < 0.3;
      }
      double jump = Math.hypot(frame.x - pose.getX(), frame.y - pose.getY());
      if (jump < 1.0 || DriverStation.isDisabled()) {
        rejectingSince = Double.NaN;
        return true;
      }

      if (Double.isNaN(rejectingSince)) {
        rejectingSince = now();
      }

      return !DriverStation.isAutonomous() && now() - rejectingSince > 0.5;
    }

    private boolean isUncalibrated(int camera) {
      return Double.isNaN(load("Cam" + camera + "Rms"));
    }

    private void correct(VisionFrame frame) {
      double time = frame.time - load("Cam" + frame.camera + "Latency");
      double noise = load("VisionBase") * frame.distance * frame.distance / Math.sqrt(frame.tags);

      Optional<Rotation2d> heading = headings.getSample(time);
      if (heading.isEmpty()) {
        return;
      }
      double late = Math.abs(MathUtil.angleModulus(frame.yaw - heading.get().getRadians()));
      double swing = late * frame.distance;
      if (swing > 0.05) {
        return;
      }
      double stddev = MathUtil.clamp(Math.hypot(noise, 3.0 * swing), 0.02, 3.0);
      io.setVisionStandardDeviations(VecBuilder.fill(stddev, stddev, 9999999));
      io.addVisionMeasurement(new Pose2d(frame.x, frame.y, io.getState().Pose.getRotation()), time);
      Logger.recordOutput(
          KEY + "Limelight/" + LIMELIGHTS[frame.camera],
          new Pose2d(frame.x, frame.y, Rotation2d.fromRadians(frame.yaw)));
    }
  }

  private Command choreoPathTest() {
    String picked = pathChooser.getSelected();
    String name = picked == null ? PATHS[0] : picked;
    Optional<Trajectory<SwerveSample>> loaded = Choreo.loadTrajectory(name);
    if (loaded.isEmpty() || loaded.get().samples().size() < 2) {
      return Commands.runOnce(
          () ->
              abort(
                  name
                      + ".traj is missing, empty, or saved by an old Choreo version."
                      + " Open it in the current Choreo, press Generate, and deploy."));
    }
    Trajectory<SwerveSample> path = loaded.get();
    SwerveSample first = path.getInitialSample(false).orElseThrow();
    if (Math.hypot(first.vx, first.vy) > 0.1 || Math.abs(first.omega) > 0.1) {
      return Commands.runOnce(() -> abort(name + " does not start from a stop."));
    }

    double ahead = 0.0;
    double behind = 0.0;
    double left = 0.0;
    double right = 0.0;
    for (SwerveSample s : path.samples()) {
      Translation2d spot =
          new Translation2d(s.x - first.x, s.y - first.y)
              .rotateBy(Rotation2d.fromRadians(-first.heading));
      ahead = Math.max(ahead, spot.getX());
      behind = Math.max(behind, -spot.getX());
      left = Math.max(left, spot.getY());
      right = Math.max(right, -spot.getY());
    }
    if (Math.max(Math.max(ahead, behind), Math.max(left, right)) > spaceMeters()) {
      String needs =
          String.format(
              "%s needs %.0f ft ahead, %.0f ft behind, %.0f ft left and %.0f ft right."
                  + " Move somewhere bigger, then raise SpaceFeet.",
              name,
              Math.ceil(Units.metersToFeet(ahead)),
              Math.ceil(Units.metersToFeet(behind)),
              Math.ceil(Units.metersToFeet(left)),
              Math.ceil(Units.metersToFeet(right)));
      return Commands.runOnce(() -> abort(needs));
    }

    double kp = savedOr("TranslationKp", DEFAULT_TRANSLATION_KP);
    double headingKp = savedOr("HeadingKp", DEFAULT_HEADING_KP);
    boolean useForce = isDone(Test.PATH_KP) && load("UseForce") > 0.5;
    double maxV = MAX_CORRECTION_MPS;
    double maxOmega = MAX_CORRECTION_RAD_PER_SEC;
    Pose2d[] origin = new Pose2d[1];
    double[] startTime = new double[1];

    double[] stats = new double[6];

    return new FunctionalCommand(
        () -> {
          origin[0] = io.getState().Pose;
          startTime[0] = now();
          Arrays.fill(stats, 0.0);
        },
        () -> {
          double t = Math.min(now() - startTime[0], path.getTotalTime());
          SwerveSample s = path.sampleAt(t, false).orElseThrow();

          Rotation2d turn = origin[0].getRotation().minus(Rotation2d.fromRadians(first.heading));
          Translation2d target =
              origin[0]
                  .getTranslation()
                  .plus(new Translation2d(s.x - first.x, s.y - first.y).rotateBy(turn));
          Translation2d velocity = new Translation2d(s.vx, s.vy).rotateBy(turn);
          Rotation2d targetHeading = Rotation2d.fromRadians(s.heading).plus(turn);

          Pose2d pose = io.getState().Pose;
          Translation2d error = target.minus(pose.getTranslation());
          double headingError = targetHeading.minus(pose.getRotation()).getRadians();
          ChassisSpeeds field =
              new ChassisSpeeds(
                  velocity.getX() + MathUtil.clamp(kp * error.getX(), -maxV, maxV),
                  velocity.getY() + MathUtil.clamp(kp * error.getY(), -maxV, maxV),
                  s.omega + MathUtil.clamp(headingKp * headingError, -maxOmega, maxOmega));
          ChassisSpeeds robot = ChassisSpeeds.fromFieldRelativeSpeeds(field, pose.getRotation());
          double[] forceX = new double[4];
          double[] forceY = new double[4];
          if (useForce && now() - startTime[0] < path.getTotalTime()) {
            Rotation2d toRobot = turn.minus(pose.getRotation());
            for (int i = 0; i < 4; i++) {
              Translation2d f =
                  new Translation2d(s.moduleForcesX()[i], s.moduleForcesY()[i]).rotateBy(toRobot);
              forceX[i] = f.getX();
              forceY[i] = f.getY();
            }
          }
          driveRobot(
              robot.vxMetersPerSecond,
              robot.vyMetersPerSecond,
              robot.omegaRadiansPerSecond,
              forceX,
              forceY);

          double distance = error.getNorm();
          stats[0] += distance * distance;
          stats[1] = Math.max(stats[1], distance);
          stats[2] += headingError * headingError;
          double speed = velocity.getNorm();
          if (speed > 0.5) {
            stats[3] +=
                (error.getX() * velocity.getX() + error.getY() * velocity.getY()) / (speed * speed);
            stats[4]++;
          }
          stats[5]++;
          Logger.recordOutput(KEY + "Path/Target", new Pose2d(target, targetHeading));
          Logger.recordOutput(KEY + "Path/Actual", pose);
          Logger.recordOutput(KEY + "Path/ErrorMeters", distance);
        },
        interrupted -> {
          stop();
          if (!interrupted && stats[5] > 0) {
            Preferences.setString(KEY + "PathName", name);
            save("PathRms", Math.sqrt(stats[0] / stats[5]));
            save("PathMax", stats[1]);
            save("PathHeadingRms", Math.sqrt(stats[2] / stats[5]));
            save("PathLag", stats[4] > 0 ? stats[3] / stats[4] : 0.0);
          }
        },
        () -> now() - startTime[0] > path.getTotalTime() + 0.4,
        swerve);
  }

  private double momentOfInertia() {
    return massKg() * BASE_RADIUS * BASE_RADIUS * load("SpinKa") / load("DriveKa");
  }

  private double coefficientOfFriction(double amps) {
    double friction = isDone(Test.DRIVE_SYSID) ? load("DriveKs") / MOTOR_OHMS : 0.0;
    return 4.0
        * Math.max(0.0, amps - friction)
        * MOTOR_KT
        * GEARING
        / (CONFIG_RADIUS * massKg() * GRAVITY);
  }

  private double choreoMaxMotorRps() {
    double max = 0.8 * 12.0 / load("DriveKv");
    return isDone(Test.FULL_POWER) ? Math.min(max, 0.95 * load("TopRps")) : max;
  }

  private double choreoMaxTorque() {
    double accel = load("LaunchRps2") * metersPerMotorRotation();
    return SAFETY * massKg() * accel * CONFIG_RADIUS / (4.0 * GEARING);
  }

  private double driveKp() {
    return isDone(Test.DRIVE_KP)
        ? load("DriveKp")
        : MathUtil.clamp(load("DriveKa") / 0.03 - load("DriveKv"), 0.05, 0.5);
  }

  private double planningCof() {
    if (isDone(Test.WHEEL_SLIP)) {
      return SAFETY * coefficientOfFriction(load("SlipAmps"));
    }
    if (isDone(Test.FULL_POWER) && (load("GripCof") > 0.3 || load("GripSlipped") > 0.5)) {
      double grip = SAFETY * load("GripCof");
      return load("GripSlipped") > 0.5 ? grip : Math.max(1.0, grip);
    }
    return 1.0;
  }

  private String gripSource() {
    if (isDone(Test.WHEEL_SLIP)) {
      return "measured on the wall";
    }
    if (isDone(Test.FULL_POWER) && load("GripSlipped") > 0.5) {
      return "measured by the launch";
    }
    return "safe value, the wheels never slipped";
  }

  private double slipAmps() {
    double friction = isDone(Test.DRIVE_SYSID) ? load("DriveKs") / MOTOR_OHMS : 0.0;
    return planningCof() * massKg() * GRAVITY * CONFIG_RADIUS / (4.0 * GEARING * MOTOR_KT)
        + friction;
  }

  private void publishResults() {
    List<String> out = new ArrayList<>();
    boolean drive = isDone(Test.DRIVE_SYSID);
    out.add("=== CHOREO TUNER RESULTS ===");
    out.add(
        "--- Choreo app > Robot Config (pathsforcoralbluetwoandredfour.chor), then regenerate paths"
            + " ---");
    out.add(String.format("Mass: %.1f lbs", ROBOT_MASS_LBS));
    out.add(
        drive && isDone(Test.ROTATION_SYSID)
            ? number("MOI", "%.2f kg m^2", momentOfInertia())
                + String.format(
                    "  (+/- %.0f%%)",
                    100.0 * Math.max(0.01, Math.hypot(load("DriveError"), load("SpinError"))))
            : "MOI: run tests 1 and 2");
    out.add(
        String.format(
            "Bumper Front / Back / Side: %.3f in / %.3f in / %.3f in",
            BUMPER_FRONT_INCHES, BUMPER_BACK_INCHES, BUMPER_SIDE_INCHES));
    out.add(String.format("Gearing (Motor Rev/Wheel Rev): %.4f", GEARING));
    out.add(String.format("WheelRadiusInches: %.3f in", WHEEL_RADIUS_INCHES));
    out.add(
        isDone(Test.FULL_POWER)
            ? number("MotorMaxSpeedRPM", "%.0f RPM", 60.0 * choreoMaxMotorRps())
            : String.format("MotorMaxSpeedRPM: %.0f RPM%s", MOTOR_MAX_RPM, NOT_MEASURED));
    out.add(
        isDone(Test.FULL_POWER)
            ? number("MotorMaxTorqueNm", "%.2f N m", choreoMaxTorque())
            : String.format("MotorMaxTorqueNm: %.2f N m%s", MOTOR_MAX_TORQUE_NM, NOT_MEASURED));
    out.add(
        isDone(Test.WHEEL_SLIP) || isDone(Test.FULL_POWER)
            ? number("WheelCOF", "%.2f", planningCof()) + "  (" + gripSource() + ")"
            : String.format("WheelCOF: %.2f%s", WHEEL_COF, NOT_MEASURED));
    out.add(
        String.format(
            "Front Mod X / Front Left Y: %.3f in / %.3f in", MODULE_X_INCHES, MODULE_Y_INCHES));
    out.add(
        String.format(
            "Back Mod X / Back Left Y: -%.3f in / %.3f in", MODULE_X_INCHES, MODULE_Y_INCHES));

    out.add("--- SwerveConstants.java ---");
    if (drive) {
      out.add(number("DRIVE_KS", "%.4f", load("DriveKs")));
      out.add(number("DRIVE_KV", "%.5f", load("DriveKv")));
      out.add(number("DRIVE_KA", "%.5f", load("DriveKa")));
      out.add(
          isDone(Test.DRIVE_KP) ? number("DRIVE_KP", "%.3f", driveKp()) : "DRIVE_KP: run test 4");
    } else {
      out.add("DRIVE_KS / KV / KA: run test 1");
    }
    if (isDone(Test.PATH_KP)) {
      out.add(number("AUTO_TRANSLATION_KP", "%.2f", load("TranslationKp")));
      out.add(number("AUTO_HEADING_KP", "%.2f", load("HeadingKp")));
      out.add(
          String.format(
              "AUTO_USE_WHEEL_FORCE_FEEDFORWARD: %b  (error %.1f in with it, %.1f in without)",
              load("UseForce") > 0.5,
              Units.metersToInches(load("ErrorWithForce")),
              Units.metersToInches(load("ErrorWithoutForce"))));
    } else {
      out.add("AUTO_TRANSLATION_KP / AUTO_HEADING_KP: run test 5");
    }

    out.add("--- TunerConstants.java ---");
    out.add(
        drive
            ? number(
                "kSpeedAt12Volts",
                "%.2f m/s",
                (12.0 - load("DriveKs")) / load("DriveKv") * metersPerMotorRotation())
            : "kSpeedAt12Volts: run test 1");
    if (isDone(Test.WHEEL_SLIP) || isDone(Test.FULL_POWER)) {
      out.add(number("kSlipCurrent", "%.0f A", slipAmps()) + "  (" + gripSource() + ")");
    } else {
      out.add("kSlipCurrent: run test 3");
    }

    if (LIMELIGHTS.length > 0) {
      addLimelightResults(out);
    }

    if (isDone(Test.CHOREO_PATH)) {
      out.add("--- Path check: " + Preferences.getString(KEY + "PathName", "?") + " ---");
      out.add(number("PathAverageErrorInches", "%.1f", Units.metersToInches(load("PathRms"))));
      out.add(number("PathWorstErrorInches", "%.1f", Units.metersToInches(load("PathMax"))));
      out.add(number("PathHeadingErrorDeg", "%.1f", Math.toDegrees(load("PathHeadingRms"))));
      if (load("PathLag") > 0.10) {
        out.add("  Robot is falling behind: lower Motor Max Torque / Max Speed in Choreo.");
      }
    }

    for (String warning : warnings()) {
      out.add("WARNING: " + warning);
    }

    String text = String.join("\n", out);
    SmartDashboard.putString(KEY + "Results", text);
    Preferences.setString(KEY + "Report", text);
    Logger.recordOutput(KEY + "Results", text);
  }

  private void addLimelightResults(List<String> out) {
    out.add("--- Limelight ---");
    if (!isDone(Test.LIMELIGHT)) {
      out.add("Run test 6 with an AprilTag in view");
      return;
    }
    out.add(number("BASE_XY_STDDEVS", "Meters.of(%.3f) in VisionConstants", load("VisionBase")));
    for (int i = 0; i < LIMELIGHTS.length; i++) {
      String cam = "Cam" + i;
      if (Double.isNaN(load(cam + "Rms")) || load(cam + "Frames") < 60) {
        out.add(LIMELIGHTS[i] + ": did not see a tag, so it is not being used");
        continue;
      }
      double forward = Units.metersToInches(load(cam + "Forward"));
      double left = Units.metersToInches(load(cam + "Left"));
      double yaw = Math.toDegrees(load(cam + "Yaw"));
      out.add(
          String.format(
              "%s: noise %.1f in, extra delay %.0f ms",
              LIMELIGHTS[i],
              Units.metersToInches(load(cam + "Rms")),
              1000.0 * load(cam + "Latency")));
      if (Math.hypot(forward, left) > 1.0) {
        out.add(
            String.format(
                "  FIX: this camera is really %.1f in %s and %.1f in %s of where its settings say",
                Math.abs(forward),
                forward > 0 ? "forward" : "back",
                Math.abs(left),
                left > 0 ? "left" : "right"));
      }
      if (Math.abs(yaw) > 2.0) {
        out.add(
            String.format(
                "  FIX: this camera's yaw setting is off by about %.1f degrees", Math.abs(yaw)));
      }
      if (Math.abs(load(cam + "Scale") - 1.0) > 0.04) {
        out.add(
            String.format(
                "  CHECK: it saw the robot move %.0f%% of what the wheels did. Check the tag size"
                    + " setting and wheel radius",
                100.0 * load(cam + "Scale")));
      }
    }
    out.add(
        CORRECT_POSE_WITH_LIMELIGHT
            ? "Pose correction is ON in every mode"
            : "Pose correction is off (CORRECT_POSE_WITH_LIMELIGHT)");
  }

  private List<String> warnings() {
    List<String> list = new ArrayList<>();
    if (isDone(Test.DRIVE_SYSID) && isDone(Test.ROTATION_SYSID)) {
      double moi = momentOfInertia();
      double box = massKg() * (4.0 * BASE_RADIUS * BASE_RADIUS) / 12.0;
      if (moi < 0.7 * box || moi > 2.5 * box) {
        list.add(
            String.format(
                "MOI %.2f is far from the size-and-weight estimate of %.2f. Redo tests 1 and 2.",
                moi, box));
      }
      if (Math.abs(load("SpinKv") / load("DriveKv") - 1.0) > 0.1) {
        list.add("Driving and spinning gave different kV. Redo tests 1 and 2 on clean carpet.");
      }
    }
    if (isDone(Test.WHEEL_SLIP)
        && isDone(Test.FULL_POWER)
        && load("GripSlipped") > 0.5
        && Math.abs(coefficientOfFriction(load("SlipAmps")) / load("GripCof") - 1.0) > 0.25) {
      list.add("The wall and the launch gave different wheel grip. Check the robot weight.");
    }
    return list;
  }

  private String number(String name, String format, double value) {
    SmartDashboard.putNumber(KEY + "Values/" + name, value);
    Logger.recordOutput(KEY + "Values/" + name, value);
    return name + ": " + String.format(format, value);
  }

  private void publishNextStep() {
    List<Test> next = nextTests();
    if (next.isEmpty()) {
      say("ALL DONE. Copy the numbers from ChoreoTuner/Results.");
    } else {
      say(
          String.format(
              "NEXT: test %s. The robot %s. Space set to %.1f ft. Check that the front points at"
                  + " open floor, then hold the button.",
              next.get(0).label, next.get(0).motion, Units.metersToFeet(spaceMeters())));
    }
  }

  private void say(String message) {
    SmartDashboard.putString(KEY + "Status", message);
    Logger.recordOutput(KEY + "Status", message);
    System.out.println("[ChoreoTuner] " + message);
  }

  private static void save(String name, double value) {
    if (Double.isFinite(value)) {
      Preferences.setDouble(KEY + name, value);
    } else {
      Preferences.remove(KEY + name);
    }
  }

  private static double load(String name) {
    return Preferences.getDouble(KEY + name, Double.NaN);
  }

  private double savedOr(String name, double fallback) {
    return isDone(Test.PATH_KP) ? load(name) : fallback;
  }

  private static boolean isDone(Test test) {
    return Preferences.getBoolean(KEY + "Done/" + test.name(), false);
  }

  private static double massKg() {
    return Units.lbsToKilograms(ROBOT_MASS_LBS);
  }

  private static double metersPerMotorRotation() {
    return 2.0 * Math.PI * CONFIG_RADIUS / GEARING;
  }

  private static double now() {
    return Timer.getFPGATimestamp();
  }

  private double yawRad() {
    return Math.toRadians(io.getPigeon2().getYaw().getValueAsDouble());
  }

  private Sample sample() {
    double time = 0.0;
    double rotations = 0.0;
    double rps = 0.0;
    double volts = 0.0;
    double amps = 0.0;
    for (int i = 0; i < 4; i++) {
      TalonFX motor = driveMotors.get(i);
      var velocity = motor.getVelocity();
      if (!velocity.getStatus().isOK()) {
        abort("lost the " + SwerveConstants.MODULE_NAMES[i] + " drive motor on CAN.");
      }

      time += velocity.getTimestamp().getTime() / 4.0;
      rps += velocity.getValueAsDouble() / 4.0;
      rotations += motor.getPosition().getValueAsDouble() / 4.0;
      volts += motor.getMotorVoltage().getValueAsDouble() / 4.0;
      amps += Math.abs(motor.getStatorCurrent().getValueAsDouble()) / 4.0;
    }
    Sample s = new Sample(time, rotations, rps, volts, amps, yawRad());

    Logger.recordOutput(KEY + "SysId/PositionRotations", rotations);
    Logger.recordOutput(KEY + "SysId/VelocityRps", rps);
    Logger.recordOutput(KEY + "SysId/Volts", volts);
    Logger.recordOutput(KEY + "SysId/StatorAmps", amps);
    return s;
  }

  private void applyVolts(boolean spin, double volts) {
    if (spin) {
      io.setSwerveState(
          spinVolts.withRotationalRate(volts / 12.0 * CONFIG_12V_SPEED / BASE_RADIUS));
    } else {
      io.setSwerveState(straightVolts.withVolts(volts));
    }
  }

  private void driveRobot(double vx, double vy, double omega) {
    driveRobot(vx, vy, omega, new double[4], new double[4]);
  }

  private void driveRobot(double vx, double vy, double omega, double[] forceX, double[] forceY) {
    io.setSwerveState(
        speedRequest
            .withSpeeds(new ChassisSpeeds(vx, vy, omega))
            .withWheelForceFeedforwardsX(forceX)
            .withWheelForceFeedforwardsY(forceY));
  }

  private void stop() {
    driveRobot(0, 0, 0);
  }

  private Command aim(boolean spin) {
    return swerve.run(() -> applyVolts(spin, 0.0)).withTimeout(0.8);
  }

  private Command coast(double seconds) {
    return swerve.run(this::stop).withTimeout(seconds);
  }

  private class AxisTracker {
    private final boolean heading;
    private Pose2d origin = new Pose2d();
    private double startYaw;

    AxisTracker(boolean heading) {
      this.heading = heading;
    }

    void start() {
      origin = io.getState().Pose;
      startYaw = yawRad();
    }

    double position() {
      return heading
          ? yawRad() - startYaw
          : io.getState()
              .Pose
              .getTranslation()
              .minus(origin.getTranslation())
              .rotateBy(origin.getRotation().unaryMinus())
              .getX();
    }

    void drive(double speed) {
      if (heading) {
        driveRobot(0, 0, speed);
      } else {
        driveRobot(speed, 0, 0);
      }
    }
  }

  record Sample(double time, double rotations, double rps, double volts, double amps, double yaw) {}

  record Fit(double kS, double kV, double kA, double r2) {}

  static class Run {
    final int direction;
    final boolean dynamic;
    final List<Sample> samples = new ArrayList<>();

    Run(int direction, boolean dynamic) {
      this.direction = direction;
      this.dynamic = dynamic;
    }
  }

  static Fit fitFeedforward(List<Run> runs) {
    double[][] m = new double[3][4];
    List<double[]> rows = new ArrayList<>();
    final int window = 3;
    for (Run run : runs) {
      List<Sample> s = new ArrayList<>();
      double peak = 0.0;
      for (Sample sample : run.samples) {
        if (s.isEmpty() || sample.time > s.get(s.size() - 1).time + 1e-4) {
          s.add(sample);
        }
        peak = Math.max(peak, Math.abs(sample.volts));
      }
      for (int i = 0; i + window < s.size(); i++) {
        Sample a = s.get(i);
        Sample b = s.get(i + window);
        double dt = b.time - a.time;
        double dx = b.rotations - a.rotations;

        if (run.direction * dx / dt < 1.0
            || (run.dynamic && Math.abs(a.volts) < 0.8 * peak)
            || dt > 0.3) {
          continue;
        }
        double voltSeconds = 0.0;
        for (int j = i; j < i + window; j++) {
          Sample p = s.get(j);
          Sample q = s.get(j + 1);
          voltSeconds += 0.5 * (p.volts + q.volts) * (q.time - p.time);
        }
        rows.add(new double[] {run.direction * dt, dx, b.rps - a.rps, voltSeconds});
      }
    }
    if (rows.size() < 20) {
      return null;
    }

    double mean = 0.0;
    for (double[] row : rows) {
      mean += row[3] / rows.size();
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 4; j++) {
          m[i][j] += row[i] * row[j];
        }
      }
    }
    double[] solution = solve(m);
    if (solution == null) {
      return null;
    }
    double kS = solution[0];
    double kV = solution[1];
    double kA = solution[2];

    double residual = 0.0;
    double total = 0.0;
    for (double[] row : rows) {
      double error = row[3] - (kS * row[0] + kV * row[1] + kA * row[2]);
      residual += error * error;
      total += (row[3] - mean) * (row[3] - mean);
    }
    return new Fit(kS, kV, kA, total > 0 ? 1.0 - residual / total : 0.0);
  }

  static double[] solve(double[][] m) {
    int n = m.length;
    for (int col = 0; col < n; col++) {
      int pivot = col;
      for (int r = col + 1; r < n; r++) {
        if (Math.abs(m[r][col]) > Math.abs(m[pivot][col])) {
          pivot = r;
        }
      }
      double[] swap = m[col];
      m[col] = m[pivot];
      m[pivot] = swap;
      if (Math.abs(m[col][col]) < 1e-9) {
        return null;
      }
      for (int r = 0; r < n; r++) {
        if (r != col) {
          double factor = m[r][col] / m[col][col];
          for (int j = col; j <= n; j++) {
            m[r][j] -= factor * m[col][j];
          }
        }
      }
    }
    double[] solution = new double[n];
    for (int i = 0; i < n; i++) {
      solution[i] = m[i][n] / m[i][i];
    }
    return solution;
  }

  static double crossingTime(List<Sample> log, double rps) {
    for (int i = 1; i < log.size(); i++) {
      Sample a = log.get(i - 1);
      Sample b = log.get(i);
      if (a.rps < rps && b.rps >= rps) {
        return a.time + (b.time - a.time) * (rps - a.rps) / (b.rps - a.rps);
      }
    }
    return Double.NaN;
  }
}
