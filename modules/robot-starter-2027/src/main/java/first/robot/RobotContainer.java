// Pitstop training lesson: Robot Starter (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

// Changed in 2027: commands are in org.wpilib.command2 (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
// Changed in 2027: geometry is in org.wpilib.math.geometry (was edu.wpi.first.math.geometry).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
// Changed in 2027: Timer is in org.wpilib.system (was edu.wpi.first.wpilibj.Timer).
import org.wpilib.system.Timer;
// Changed in 2027: WPILib's built-in Telemetry logs values (was AdvantageKit's Logger).
import org.wpilib.telemetry.Telemetry;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together, and the file you edit. {@link Robot} calls {@link #robotPeriodic()}
 * every loop, so you can focus on your code below.
 *
 * <p>In a bigger command-based robot this class creates the <b>subsystems</b> (the robot's
 * mechanisms, each in its own file under {@code subsystems/}), connects controller buttons to
 * <b>commands</b>, and lists the autonomous routines. This starter has the last of those, an
 * autonomous chooser that shows up in the Driver Station's Auto tab. It also logs a counter that
 * increments every loop and a robot pose that drives in a circle, both through WPILib's {@link
 * Telemetry}. Open them in AdvantageScope to confirm that edit -> run -> telemetry works end to
 * end, then start replacing this with your own code.
 */
public class RobotContainer {
  // A stopwatch. timer.get() returns the seconds since start(), which drives the circle below.
  private final Timer timer = new Timer();

  // The list of autonomous routines. Each entry is a name (what the driver sees) and a Command
  // (what runs).
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private final Selectable<Command> autoChooser = new Selectable<>();

  // A field, not a local variable, so its value survives from one loop to the next. long holds
  // whole numbers far bigger than int, so it never overflows here.
  private long counter = 0;

  public RobotContainer() {
    // Runs once, when Robot creates this object at start-up.
    timer.start();

    // Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto.
    // Commands.print(...) is a command that prints a message to the console and ends at once.
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", Commands.print("Auto: doing nothing"));
    autoChooser.add("Say hello", Commands.print("Auto: hello from autonomous!"));
    // TRY IT: add a third routine with autoChooser.add("...", Commands.print("..."));
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** Called every loop (every 20 ms, 50 times a second) while the robot is running. */
  public void robotPeriodic() {
    // A counter that ticks up once per loop, so it climbs by about 50 every second. Logging it
    // under the key "Counter" makes it show up in AdvantageScope's list of values.
    // Changed in 2027: Telemetry.log(...) (was Logger.recordOutput(...)).
    counter++; // TRY IT: count by 10 instead, with counter += 10;
    Telemetry.log("Counter", counter);

    // A pose that drives in a circle around the middle of the field. A pose is a position on
    // the field (x and y in meters) plus the direction the robot faces (its heading).
    double seconds = timer.get();
    // TRY IT: log the time too: Telemetry.log("Seconds", seconds);
    double radius = 2.0; // TRY IT: make the circle smaller or bigger (meters).
    double omega = 1.0; // TRY IT: go faster (radians per second; 1.0 is one lap in about 6.3 s).
    // cos and sin of the same angle trace a circle. The angle grows with time, so the robot goes
    // around; (4.0, 4.0) is the circle's center, in meters from the field's corner.
    double x = 4.0 + radius * Math.cos(omega * seconds);
    double y = 4.0 + radius * Math.sin(omega * seconds);
    // Facing 90 degrees (PI / 2 radians) ahead of the angle around the circle points the robot
    // along the circle, the way it is driving, instead of out from the center.
    Rotation2d heading = new Rotation2d(omega * seconds + Math.PI / 2);
    Telemetry.log("RobotPose", new Pose2d(x, y, heading));
  }

  /** The routine selected in the Driver Station's Auto tab; {@link Robot} schedules it. */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
