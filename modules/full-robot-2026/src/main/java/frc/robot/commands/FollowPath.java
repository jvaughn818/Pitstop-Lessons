// Pitstop training lesson: Full Robot (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.commands;

import static frc.robot.Constants.Path.kHeadingP;
import static frc.robot.Constants.Path.kTranslationP;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Drivetrain;

/**
 * Drives the robot along a {@link Trajectory} while holding a heading.
 *
 * <p>A trajectory says where the robot should be at every moment and how fast it should be going.
 * Each loop this command looks up where the robot should be <em>now</em>, then:
 *
 * <ol>
 *   <li>drives at the path's own speed, in the path's direction (feedforward), and
 *   <li>adds a correction toward the path for however far off the robot is (feedback, a PID on x
 *       and on y).
 * </ol>
 *
 * <p>Swerve can face any direction while it drives, so the robot's heading is separate from the
 * path's direction: a third PID turns the robot to {@code heading} the whole way.
 *
 * <p>This is a command written as its own class, rather than built from {@code run(...)} or
 * {@code Commands.sequence(...)}. The scheduler calls {@code initialize()} once, {@code execute()}
 * every 20 ms, and {@code end()} once {@code isFinished()} says so or something interrupts it.
 * {@link frc.robot.RobotContainer} makes one for every leg of every auto.
 */
public class FollowPath extends Command {
  private final Drivetrain drivetrain;
  private final Trajectory trajectory;
  private final Rotation2d heading;

  // P-only controllers: the correction grows with the error. See Constants.Path for the units.
  private final PIDController xController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController yController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController headingController = new PIDController(kHeadingP, 0.0, 0.0);
  // Time since the path started, used to look up where on the path the robot should be.
  private final Timer timer = new Timer();

  public FollowPath(Drivetrain drivetrain, Trajectory trajectory, Rotation2d heading) {
    this.drivetrain = drivetrain;
    this.trajectory = trajectory;
    this.heading = heading;
    // Angles wrap around: -180 and +180 degrees are the same, so turn whichever way is shorter.
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    // This command drives, so it needs the drivetrain to itself. Starting it interrupts the
    // joystick driving (the drivetrain's default command).
    addRequirements(drivetrain);
  }

  @Override
  public void initialize() {
    timer.restart();
    // Send the whole path to AdvantageScope once, so it can draw the line on the field.
    drivetrain.showPath(
        trajectory.getStates().stream().map(state -> state.poseMeters).toArray(Pose2d[]::new));
  }

  @Override
  public void execute() {
    // Where the robot should be right now, and how fast it should be going along the path.
    Trajectory.State target = trajectory.sample(timer.get());
    Pose2d targetPose = target.poseMeters;
    Pose2d pose = drivetrain.getPose();

    // Feedforward: the path's speed, in the direction the path is heading. cos and sin split one
    // speed into its x (forward) and y (left) parts.
    double speed = target.velocityMetersPerSecond;
    double vx = speed * targetPose.getRotation().getCos();
    double vy = speed * targetPose.getRotation().getSin();

    // Feedback: steer back toward the path, and turn toward the heading we want to face.
    vx += xController.calculate(pose.getX(), targetPose.getX());
    vy += yController.calculate(pose.getY(), targetPose.getY());
    double omega = headingController.calculate(pose.getRotation().getRadians(), heading.getRadians());

    // Field-relative: x and y are field directions, whichever way the robot faces.
    drivetrain.drive(vx, vy, omega, true);
    drivetrain.showPathTarget(new Pose2d(targetPose.getTranslation(), heading));
  }

  @Override
  public boolean isFinished() {
    // Done when the path's time is up. The path ends at zero speed, so the robot is stopping.
    return timer.hasElapsed(trajectory.getTotalTimeSeconds());
  }

  @Override
  public void end(boolean interrupted) {
    // Runs whether the path finished or was interrupted, so the robot never keeps driving.
    drivetrain.stop();
  }
}
