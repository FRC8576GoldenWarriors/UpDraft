package frc.robot.ChoreoAutos;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc.robot.subsystems.orca.Orca;
import frc.robot.subsystems.swerve.Swerve;

public class AutoRoutines {
  private static final String blue2First = "blue2first";
  private static final String blue2Second = "blue2second";
  private static final String blue2Third = "blue2third";
  private static final String red4first = "red4first";
  private static final String red4second = "red4second";
  private static final String red4third = "red4third";
  private static final String algae1 = "algae1";
  private static final String algae2 = "algae2";
  private static final String traingletest = "tespathtraingle";
  private static final String turntes = "tespathturn";
  private static final String forwardtest = "testpathforward";

  private final AutoFactory autoFactory;
  private final AutoChooser autoChooser;
  private final Orca orca;

  public AutoRoutines(Swerve drive, Orca orca) {
    this.orca = orca;
    autoFactory =
        new AutoFactory(drive::getPose, drive::resetOdometry, drive::followTrajectory, true, drive);
    autoChooser = new AutoChooser();
    autoChooser.addRoutine("blue2first", () -> singlePath(blue2First));
    autoChooser.addRoutine("blue2second", () -> singlePath(blue2Second));
    autoChooser.addRoutine("blue2third", () -> singlePath(blue2Third));
    autoChooser.addRoutine("red4first", () -> singlePath(red4first));
    autoChooser.addRoutine("red4second", () -> singlePath(red4second));
    autoChooser.addRoutine("red4third", () -> singlePath(red4third));
    autoChooser.addRoutine("algae1", () -> singlePath(algae1));
    autoChooser.addRoutine("algae2", () -> singlePath(algae2));
    autoChooser.addRoutine("testpathforward", () -> singlePath(forwardtest));
    autoChooser.addRoutine("tespathturn", () -> singlePath(turntes));
    autoChooser.addRoutine("tespathtraingle", () -> singlePath(traingletest));
    autoChooser.addRoutine("blue 2 coral", this::blue2auto);
    autoChooser.addRoutine("red 4 coral", this::red4auto);
    SmartDashboard.putData("choose ur auto", autoChooser);
    RobotModeTriggers.autonomous().whileTrue(autoChooser.selectedCommandScheduler());
  }

  // Go through Orca so its periodic doesn't override the intake back to IDLE every loop.
  // Orca's INTAKING state also handles moving to PICKUP_CORAL once the cradle is holding.
  private Command runIntake() {
    return Commands.startEnd(
        () -> orca.setWantedState(Orca.WantedState.INTAKE),
        () -> orca.setWantedState(Orca.WantedState.IDLE));
  }

  private AutoRoutine singlePath(String pathName) {
    AutoRoutine routine = autoFactory.newRoutine(pathName);
    AutoTrajectory traj = routine.trajectory(pathName);
    routine.active().onTrue(Commands.sequence(traj.resetOdometry(), traj.cmd()));
    return routine;
  }

  private AutoRoutine blue2auto() {
    AutoRoutine routine = autoFactory.newRoutine("blue 2 coral");
    AutoTrajectory blue2runone = routine.trajectory(blue2First);
    AutoTrajectory blue2runtwo = routine.trajectory(blue2Second);
    AutoTrajectory blue2runthree = routine.trajectory(blue2Third);

    routine.active().onTrue(Commands.sequence(blue2runone.resetOdometry(), blue2runone.cmd()));
    blue2runone.done().onTrue(blue2runtwo.cmd());
    blue2runtwo.done().onTrue(blue2runthree.cmd());

    routine.active().whileTrue(runIntake());
    return routine;
  }

  private AutoRoutine testtriangle() {
    AutoRoutine routine = autoFactory.newRoutine("test_triangle");
    AutoTrajectory traingletestuno = routine.trajectory(traingletest);

    routine
        .active()
        .onTrue(Commands.sequence(traingletestuno.resetOdometry(), traingletestuno.cmd()));
    traingletestuno.done().onTrue(traingletestuno.cmd());

    routine.active().whileTrue(runIntake());
    return routine;
  }

  private AutoRoutine testforward() {
    AutoRoutine routine = autoFactory.newRoutine("test_forward");
    AutoTrajectory forwardtestuno = routine.trajectory(forwardtest);

    routine
        .active()
        .onTrue(Commands.sequence(forwardtestuno.resetOdometry(), forwardtestuno.cmd()));
    forwardtestuno.done().onTrue(forwardtestuno.cmd());

    routine.active().whileTrue(runIntake());
    return routine;
  }

  private AutoRoutine testturn() {
    AutoRoutine routine = autoFactory.newRoutine("test_turn");
    AutoTrajectory turntestuno = routine.trajectory(turntes);

    routine.active().onTrue(Commands.sequence(turntestuno.resetOdometry(), turntestuno.cmd()));
    turntestuno.done().onTrue(turntestuno.cmd());

    routine.active().whileTrue(runIntake());
    return routine;
  }

  private AutoRoutine red4auto() {
    AutoRoutine routine = autoFactory.newRoutine("red 4 coral");
    AutoTrajectory red4runone = routine.trajectory(red4first);
    AutoTrajectory red4runtwo = routine.trajectory(red4second);
    AutoTrajectory red4runthree = routine.trajectory(red4third);

    routine.active().onTrue(Commands.sequence(red4runone.resetOdometry(), red4runone.cmd()));
    red4runone.done().onTrue(red4runtwo.cmd());
    red4runtwo.done().onTrue(red4runthree.cmd());

    routine.active().whileTrue(runIntake());
    return routine;
  }
}
