// Pitstop training lesson: Debugging (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Positions.kHighArmRadians;
import static first.robot.Constants.Positions.kHighHeightMeters;
import static first.robot.Constants.Positions.kLowArmDegrees;
import static first.robot.Constants.Positions.kLowHeightMeters;
import static first.robot.Constants.Positions.kMidArmDegrees;
import static first.robot.Constants.Positions.kMidHeightMeters;
import static first.robot.Constants.Positions.kStowArmDegrees;
import static first.robot.Constants.Positions.kStowHeightMeters;

import first.robot.subsystems.Arm;
import first.robot.subsystems.Elevator;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot and how the
 * driver controls it.
 *
 * <ul>
 *   <li><b>Subsystems</b> are the robot's mechanisms ({@link Elevator}, {@link Arm}). Each one owns
 *       its motors and knows how to move itself.
 *   <li><b>Commands</b> are actions ("move the elevator to 0.7 m"). Subsystems hand them out, and
 *       this class combines them into bigger ones, like a whole scoring position.
 *   <li><b>Triggers</b> start commands. Here they are controller buttons; {@code onTrue} means
 *       "start this command when the button is pressed".
 * </ul>
 *
 * <p>The numbers for each position live in {@code Constants.Positions}. This is the file to
 * change when you add a position or a new auto.
 */
public class RobotContainer {
  // One of each subsystem, created once and shared by every command that uses it.
  private final Elevator elevator = new Elevator();
  private final Arm arm = new Arm();
  private final MechanismView view = new MechanismView();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The Auto tab lists routines by name. The routines themselves live in a map, keyed by the same
  // names, so other code can look one up by name too.
  // Changed in 2027: Selectable<String> (was SendableChooser<String>).
  private final Selectable<String> autoChooser = new Selectable<>();
  private final Map<String, Command> autos = new HashMap<>();

  public RobotContainer() {
    // TRY IT: put a breakpoint on the next line, click Debug, and use Step Into to follow how the
    // robot builds itself at startup.
    configureButtons();
    configureAutos();
  }

  /**
   * Move the elevator and the arm to a position together; finishes when both get there.
   *
   * <p>{@code Commands.parallel} runs both commands at the same time and finishes when the slower
   * one does. {@code Commands.sequence} (used in the autos below) runs commands one after another.
   */
  private Command position(double heightMeters, double armDegrees) {
    return Commands.parallel(elevator.moveTo(heightMeters), arm.moveTo(armDegrees));
  }

  // The four scoring positions. Each call builds a fresh command, so the same position can be
  // used by a button and by an auto without the two getting in each other's way.
  private Command stow() {
    return position(kStowHeightMeters, kStowArmDegrees);
  }

  private Command low() {
    return position(kLowHeightMeters, kLowArmDegrees);
  }

  private Command mid() {
    return position(kMidHeightMeters, kMidArmDegrees);
  }

  private Command high() {
    return position(kHighHeightMeters, kHighArmRadians);
  }

  /**
   * In Teleop: A (K key) stows, B (L) goes low, X (J) mid, and Y (I) high. Hold Teleop and press
   * them in any order.
   *
   * <p>Pressing a new button while the mechanism is still moving interrupts the old command: both
   * use the elevator and the arm, and a subsystem runs one command at a time.
   */
  private void configureButtons() {
    driver.a().onTrue(stow());
    driver.b().onTrue(low());
    driver.x().onTrue(mid());
    driver.y().onTrue(high());
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    autos.put("Do nothing", Commands.none());
    autos.put(
        "Score high, then stow", Commands.sequence(high(), Commands.waitSeconds(1.0), stow()));
    autos.put(
        "Visit each position",
        Commands.sequence(
            low(),
            Commands.waitSeconds(0.5),
            mid(),
            Commands.waitSeconds(0.5),
            high(),
            Commands.waitSeconds(0.5),
            stow()));

    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", "Do nothing");
    autoChooser.add("Score high, then stow", "Score high, then stow");
    autoChooser.add("Visit every position", "Visit every position");
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** Called every loop by {@link Robot}. */
  public void robotPeriodic() {
    view.update(elevator, arm);
  }

  /** The routine picked in the Auto tab. */
  public Command getAutonomousCommand() {
    String name = autoChooser.getSelected();
    Command routine = autos.get(name);
    // A command can only be scheduled once. asProxy() wraps it so the same routine can run again
    // the next time Auto is enabled.
    return routine.asProxy();
  }
}
