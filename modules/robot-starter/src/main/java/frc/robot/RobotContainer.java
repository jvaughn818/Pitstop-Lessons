// Pitstop training lesson: Robot Starter
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.Logger;

/**
 * Wires the robot together, and the file you edit. {@link Robot} handles the AdvantageKit logging
 * setup and calls {@link #robotPeriodic()} every loop, so you can focus on your code below.
 *
 * <p>In a bigger command-based robot this class creates the <b>subsystems</b> (the robot's
 * mechanisms, each in its own file under {@code subsystems/}), connects controller buttons to
 * <b>commands</b>, and lists the autonomous routines. This starter has none of those yet: it logs a
 * counter that increments every loop and a robot pose that drives in a circle, both through
 * AdvantageKit's {@link Logger}. Open them in AdvantageScope to confirm that edit -> run ->
 * telemetry works end to end, then start replacing this with your own code.
 */
public class RobotContainer {
  // A stopwatch. timer.get() returns the seconds since start(), which drives the circle below.
  private final Timer timer = new Timer();

  // A field, not a local variable, so its value survives from one loop to the next. long holds
  // whole numbers far bigger than int, so it never overflows here.
  private long counter = 0;

  public RobotContainer() {
    // Runs once, when Robot creates this object at start-up.
    timer.start();
  }

  /** Called every loop (every 20 ms, 50 times a second) while the robot is running. */
  public void robotPeriodic() {
    // Run the command scheduler so subsystems and commands you add keep working. Every 20 ms it
    // runs each subsystem's periodic(), starts commands whose buttons were pressed, and runs one
    // step of every running command. Without this line no command would ever run.
    CommandScheduler.getInstance().run();

    // A counter that ticks up once per loop, so it climbs by about 50 every second. Logging it
    // under the key "Counter" makes it show up in AdvantageScope's list of values.
    counter++; // TRY IT: count by 10 instead, with counter += 10;
    Logger.recordOutput("Counter", counter);

    // A pose that drives in a circle around the middle of the field. A pose is a position on
    // the field (x and y in meters) plus the direction the robot faces (its heading).
    double seconds = timer.get();
    // TRY IT: log the time too: Logger.recordOutput("Seconds", seconds);
    double radius = 2.0; // TRY IT: make the circle smaller or bigger (meters).
    double omega = 1.0; // TRY IT: go faster (radians per second; 1.0 is one lap in about 6.3 s).
    // cos and sin of the same angle trace a circle. The angle grows with time, so the robot goes
    // around; (4.0, 4.0) is the circle's center, in meters from the field's corner.
    double x = 4.0 + radius * Math.cos(omega * seconds);
    double y = 4.0 + radius * Math.sin(omega * seconds);
    // Facing 90 degrees (PI / 2 radians) ahead of the angle around the circle points the robot
    // along the circle, the way it is driving, instead of out from the center.
    Rotation2d heading = new Rotation2d(omega * seconds + Math.PI / 2);
    Logger.recordOutput("RobotPose", new Pose2d(x, y, heading));
  }
}
