package frc.robot.autos;

import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.swerve.Swerve;

/** Builds autonomous routines without exposing the hardware IO layer. */
public class ChoreoAutos {
  private final Swerve swerve;
  private final AutoFactory autoFactory;

  public ChoreoAutos(Swerve swerve) {
    this.swerve = swerve;
    autoFactory =
        new AutoFactory(
            swerve::getPose, swerve::resetOdometry, swerve::followTrajectory, true, swerve);
  }

  /** Every path acquires Swerve and stops it on normal completion or cancellation. */
  public Command follow(AutoTrajectory trajectory) {
    return trajectory
        .cmd()
        .beforeStarting(swerve::beginTrajectory)
        .finallyDo(interrupted -> swerve.stopTrajectory());
  }

  /** A fresh routine per autonomous enable. Path name is the .traj filename without extension. */
  public Command simplePath() {
    return singlePath("SimplePath");
  }

  /** Reuse for a low-speed test path or other single-path autos. */
  public Command singlePath(String name) {
    AutoRoutine routine = autoFactory.newRoutine(name);
    AutoTrajectory trajectory = routine.trajectory(name);
    boolean[] finished = {false};

    // The event loop schedules this command separately from routine.cmd().
    Command sequence =
        Commands.sequence(trajectory.resetOdometry(), follow(trajectory))
            .finallyDo(
                interrupted -> {
                  swerve.stopTrajectory();
                  finished[0] = true;
                });
    routine.active().onTrue(sequence);

    // Neither branch can require Swerve: the event loop schedules the child separately.
    // Validate the starting pose before polling: missing files or alliance must not move the robot.
    return Commands.either(
            routine
                .cmd(() -> finished[0] || !DriverStation.isAutonomousEnabled())
                .finallyDo(
                    interrupted -> {
                      sequence.cancel();
                      swerve.stopTrajectory();
                    }),
            Commands.runOnce(
                () -> {
                  swerve.stopTrajectory();
                  DriverStation.reportError(
                      "Cannot start Choreo auto: no initial pose or alliance for " + name, false);
                }),
            () ->
                DriverStation.isAutonomousEnabled()
                    && DriverStation.getAlliance().isPresent()
                    && trajectory.getInitialPose().isPresent())
        .withName("Choreo/" + name);
  }
}
