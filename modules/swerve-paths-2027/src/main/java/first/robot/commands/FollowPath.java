// Pitstop training lesson: Swerve Paths (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: package first.robot.commands (was frc.robot.commands).
package first.robot.commands;

import static first.robot.Constants.Path.kHeadingP;
import static first.robot.Constants.Path.kTranslationP;

import first.robot.subsystems.Drivetrain;
// Changed in 2027: Command is in org.wpilib.command2 (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
// Changed in 2027: the math classes are in org.wpilib.math (was edu.wpi.first.math), and a
// trajectory is a DrivetrainSplineTrajectory of DrivetrainSplineSamples (was a Trajectory of
// Trajectory.States).
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.trajectory.DrivetrainSplineSample;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
// Changed in 2027: Timer is in org.wpilib.system (was edu.wpi.first.wpilibj).
import org.wpilib.system.Timer;

/**
 * Drives the robot along a {@link DrivetrainSplineTrajectory} while holding a heading. This is the
 * lesson's main idea: {@code RobotContainer} makes the trajectories, and this command follows one.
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
 * <p>WPILib 2027 has no ready-made {@code HolonomicDriveController}, which is one reason this
 * lesson writes its own follower. PathPlanner's follower, in a later lesson, does the same three
 * steps.
 */
public class FollowPath extends Command {
  private final Drivetrain drivetrain;
  // Changed in 2027: DrivetrainSplineTrajectory (was Trajectory).
  private final DrivetrainSplineTrajectory trajectory;
  private final Rotation2d heading;

  // Only P is used: speed toward the path in proportion to how far off it is. The feedforward
  // does most of the work, so the feedback only has to fix small errors.
  private final PIDController xController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController yController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController headingController = new PIDController(kHeadingP, 0.0, 0.0);

  // Time since the path started. The trajectory is indexed by time, not by distance.
  private final Timer timer = new Timer();

  public FollowPath(Drivetrain drivetrain, DrivetrainSplineTrajectory trajectory, Rotation2d heading) {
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
    // Changed in 2027: getSamples() and sample.pose (were getStates() and state.poseMeters).
    drivetrain.showPath(
        trajectory.getSamples().stream().map(sample -> sample.pose).toArray(Pose2d[]::new));
  }

  /** Runs every 20 ms while the command is scheduled: one step along the path. */
  @Override
  public void execute() {
    // Where the robot should be right now, and how fast it should be going along the path.
    // Changed in 2027: trajectory.sampleAt(time) returns a DrivetrainSplineSample, with .pose
    // (was trajectory.sample(time), a Trajectory.State with .poseMeters).
    DrivetrainSplineSample target = trajectory.sampleAt(timer.get());
    Pose2d targetPose = target.pose;
    Pose2d pose = drivetrain.getPose();

    // Feedforward: the path's speed, in the direction the path is heading. The pose's rotation is
    // the direction of travel, so cos and sin split the speed into field x and y parts (m/s).
    // Changed in 2027: target.forwardVelocity() (was target.velocityMetersPerSecond).
    double speed = target.forwardVelocity();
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
    drivetrain.driveAlongField(vx, vy, omega);
    // The green "ghost" in AdvantageScope: where the path is now, facing the heading we asked for.
    drivetrain.showPathTarget(new Pose2d(targetPose.getTranslation(), heading));
  }

  /** The scheduler asks this every loop. The command ends once the path's time is up. */
  @Override
  public boolean isFinished() {
    // Changed in 2027: trajectory.duration() (was trajectory.getTotalTimeSeconds()).
    return timer.get() >= trajectory.duration();
  }

  /** Runs once when the command ends, or is interrupted (for example, Auto is disabled). */
  @Override
  public void end(boolean interrupted) {
    drivetrain.stop();
  }
}
