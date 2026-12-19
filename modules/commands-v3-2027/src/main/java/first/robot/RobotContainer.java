// Pitstop training lesson: Commands v3: Elevator and Arm (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDriverControllerPort;
import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.Arm;
import first.robot.mechanisms.Elevator;
// Commands v3: everything comes from org.wpilib.command3. Commands v2 used org.wpilib.command2
// and its Commands factory class.
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot, how the
 * driver controls it, and the autonomous routines.
 *
 * <ul>
 *   <li><b>Mechanisms</b> are the robot's moving parts ({@link Elevator}, {@link Arm}). Each one
 *       hands out commands that move it.
 *   <li><b>Commands</b> are actions ("move the elevator to 0.7 m"). This class combines them into
 *       bigger ones, like a whole scoring position or an auto.
 *   <li><b>Triggers</b> start commands: controller buttons, and here also the robot's mode
 *       ({@link RobotModeTriggers}), which runs the auto.
 * </ul>
 */
public class RobotContainer {
  private final Elevator elevator = new Elevator();
  private final Arm arm = new Arm();
  private final MechanismView view = new MechanismView();

  // Commands v3: the same controller class as v2, from org.wpilib.command3.button.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  private final Selectable<Command> autoChooser = new Selectable<>();

  public RobotContainer() {
    configureButtons();
    configureAutos();
  }

  /**
   * Move the elevator and the arm to a position together; finishes when both get there.
   *
   * <p>{@code Command.parallel(...)} runs commands at the same time and finishes when all of them
   * have. Commands v3 builds groups with a builder, so the group needs a name too.
   */
  private Command position(String name, double heightMeters, double armDegrees) {
    return Command.parallel(elevator.moveTo(heightMeters), arm.moveTo(armDegrees)).named(name);
  }

  // The four scoring positions. Each call builds a fresh command.
  private Command stow() {
    return position("Stow", 0.0, -60.0);
  }

  private Command low() {
    return position("Low", 0.3, 0.0);
  }

  private Command mid() {
    return position("Mid", 0.7, 30.0);
  }

  private Command high() {
    return position("High", 1.15, 60.0);
  }

  /**
   * In Teleop: A (K key) stows, B (L) goes low, X (J) mid, and Y (I) high.
   *
   * <p>Pressing a new button while the mechanism is still moving interrupts the old command: both
   * use the elevator and the arm, and a mechanism runs one command at a time. That works the same
   * way in v2 and v3.
   */
  private void configureButtons() {
    driver.a().onTrue(stow());
    driver.b().onTrue(low());
    driver.x().onTrue(mid());
    driver.y().onTrue(high());
    // TRY IT: add a fifth position on the right bumper (U key) with driver.rightBumper().
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // A command that uses no mechanism and does nothing. noRequirements(...) is for commands
    // that only coordinate other commands, like the autos below.
    autoChooser.addDefault("Do nothing", Command.noRequirements(coroutine -> {}).named("Do nothing"));

    // Built from pieces, the way v2 does it: sequence(...) runs commands one after another.
    autoChooser.add(
        "Score high, then stow",
        Command.sequence(high(), Command.waitFor(Seconds.of(1.0)).named("Wait 1 s"), stow())
            .named("Score high, then stow"));

    // Written as code, the v3 way. await(...) starts a command and waits here until it finishes;
    // wait(...) pauses for a time. The routine reads like a list of steps, and you can use
    // ordinary if statements and loops in it.
    autoChooser.add(
        "Visit every position",
        Command.noRequirements(
                coroutine -> {
                  coroutine.await(low());
                  coroutine.wait(Seconds.of(0.5));
                  coroutine.await(mid());
                  coroutine.wait(Seconds.of(0.5));
                  coroutine.await(high());
                  coroutine.wait(Seconds.of(0.5));
                  coroutine.await(stow());
                })
            .named("Visit every position"));
    // TRY IT: add an auto that goes high and back to stow three times, with a for loop.

    Tunables.publish("Auto choices", autoChooser);

    // Commands v3: the auto starts from a trigger, like a button. While the robot is enabled in
    // Auto, run whichever routine is picked; leaving Auto cancels it. (v2 did this by hand in
    // Robot.autonomousStart() and teleopStart().)
    RobotModeTriggers.autonomous()
        .whileTrue(
            Command.noRequirements(coroutine -> coroutine.await(autoChooser.getSelected()))
                .named("Selected auto"));
  }

  /** Called every loop by {@link Robot}. */
  public void robotPeriodic() {
    view.update(elevator, arm);
  }
}
