// Pitstop training lesson: Swerve Paths (2026)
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
 * Drives the robot along a {@link Trajectory} while holding a heading. This is the lesson's main
 * idea: {@code RobotContainer} makes the trajectories, and this command follows one.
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
 * <p>Teams usually use a ready-made follower for this ({@code HolonomicDriveController}, or
 * PathPlanner's in a later lesson). They do the same three steps; this one writes them out.
 */
public class FollowPath extends Command {
  private final Drivetrain drivetrain;
  private final Trajectory trajectory;
  private final Rotation2d heading;

  // Only P is used: speed toward the path in proportion to how far off it is. The feedforward
  // does most of the work, so the feedback only has to fix small errors.
  private final PIDController xController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController yController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController headingController = new PIDController(kHeadingP, 0.0, 0.0);

  // Time since the path started. The trajectory is indexed by time, not by distance.
  private final Timer timer = new Timer();

  public FollowPath(Drivetrain drivetrain, Trajectory trajectory, Rotation2d heading) {
    this.drivetrain = drivetrain;
    this.trajectory = trajectory;
    this.heading = heading;
    // Angles wrap around: -180 and +180 degrees are the same direction, so the robot turns the
    // short way instead of spinning almost a full circle.
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    // While this command runs, the scheduler won't let any other command use the drivetrain. The
    // joystick (default) command stops until the path is done.
    addRequirements(drivetrain);
  }

  /** Runs once when the command starts. */
  @Override
  public void initialize() {
    timer.restart();
    // Send the whole path to AdvantageScope so it can draw it as a line on the field.
    drivetrain.showPath(
        trajectory.getStates().stream().map(state -> state.poseMeters).toArray(Pose2d[]::new));
  }

  /** Runs every 20 ms while the command is scheduled: one step along the path. */
  @Override
  public void execute() {
    // Where the robot should be right now, and how fast it should be going along the path.
    Trajectory.State target = trajectory.sample(timer.get());
    Pose2d targetPose = target.poseMeters;
    Pose2d pose = drivetrain.getPose();

    // Feedforward: the path's speed, in the direction the path is heading. The pose's rotation is
    // the direction of travel, so cos and sin split the speed into field x and y parts (m/s).
    double speed = target.velocityMetersPerSecond;
    double vx = speed * targetPose.getRotation().getCos();
    double vy = speed * targetPose.getRotation().getSin();

    // Feedback: steer back toward the path, and turn toward the heading we want to face.
    // calculate(actual, wanted) returns kP x (wanted - actual): extra m/s for x and y, rad/s for
    // the spin.
    vx += xController.calculate(pose.getX(), targetPose.getX());
    vy += yController.calculate(pose.getY(), targetPose.getY());
    // TRY IT: make the robot face the center of the field. The heading doesn't have to be fixed.
    double omega = headingController.calculate(pose.getRotation().getRadians(), heading.getRadians());

    // true = field-relative: vx and vy are field directions, whichever way the robot is facing.
    drivetrain.drive(vx, vy, omega, true);
    // The green "ghost" in AdvantageScope: where the path is now, facing the heading we asked for.
    drivetrain.showPathTarget(new Pose2d(targetPose.getTranslation(), heading));
  }

  /** The scheduler asks this every loop. The command ends once the path's time is up. */
  @Override
  public boolean isFinished() {
    return timer.hasElapsed(trajectory.getTotalTimeSeconds());
  }

  /** Runs once when the command ends, or is interrupted (for example, Auto is disabled). */
  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }
}
