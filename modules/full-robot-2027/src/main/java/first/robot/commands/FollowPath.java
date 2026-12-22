// Pitstop training lesson: Full Robot (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.commands;

import static first.robot.Constants.Path.kHeadingP;
import static first.robot.Constants.Path.kTranslationP;

import first.robot.subsystems.Drivetrain;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
// Changed in 2027: DrivetrainSplineTrajectory and DrivetrainSplineSample (were Trajectory and
// Trajectory.State). Timer is in org.wpilib.system, Command in org.wpilib.command2.
import org.wpilib.math.trajectory.DrivetrainSplineSample;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
import org.wpilib.system.Timer;

/**
 * Drives the robot along a {@link DrivetrainSplineTrajectory} while holding a heading.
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
 * {@link first.robot.RobotContainer} makes one for every leg of every auto.
 */
public class FollowPath extends Command {
  private final Drivetrain drivetrain;
  private final DrivetrainSplineTrajectory trajectory;
  private final Rotation2d heading;

  // P-only controllers: the correction grows with the error. See Constants.Path for the units.
  private final PIDController xController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController yController = new PIDController(kTranslationP, 0.0, 0.0);
  private final PIDController headingController = new PIDController(kHeadingP, 0.0, 0.0);
  // Time since the path started, used to look up where on the path the robot should be.
  private final Timer timer = new Timer();

  public FollowPath(Drivetrain drivetrain, DrivetrainSplineTrajectory trajectory, Rotation2d heading) {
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
        // Changed in 2027: getSamples() and sample.pose (were getStates() and state.poseMeters).
        trajectory.getSamples().stream().map(sample -> sample.pose).toArray(Pose2d[]::new));
  }

  @Override
  public void execute() {
    // Where the robot should be right now, and how fast it should be going along the path.
    // Changed in 2027: sampleAt() returns a DrivetrainSplineSample with .pose (was sample()
    // returning a Trajectory.State with .poseMeters).
    DrivetrainSplineSample target = trajectory.sampleAt(timer.get());
    Pose2d targetPose = target.pose;
    Pose2d pose = drivetrain.getPose();

    // Feedforward: the path's speed, in the direction the path is heading. cos and sin split one
    // speed into its x (forward) and y (left) parts.
    // Changed in 2027: target.forwardVelocity(), in m/s (was the velocityMetersPerSecond field).
    double speed = target.forwardVelocity();
    double vx = speed * targetPose.getRotation().getCos();
    double vy = speed * targetPose.getRotation().getSin();

    // Feedback: steer back toward the path, and turn toward the heading we want to face.
    vx += xController.calculate(pose.getX(), targetPose.getX());
    vy += yController.calculate(pose.getY(), targetPose.getY());
    double omega = headingController.calculate(pose.getRotation().getRadians(), heading.getRadians());

    // Field-relative: x and y are field directions, whichever way the robot faces.
    drivetrain.driveAlongField(vx, vy, omega);
    drivetrain.showPathTarget(new Pose2d(targetPose.getTranslation(), heading));
  }

  @Override
  public boolean isFinished() {
    // Done when the path's time is up. The path ends at zero speed, so the robot is stopping.
    // Changed in 2027: trajectory.duration(), in seconds (was getTotalTimeSeconds()).
    return timer.get() >= trajectory.duration();
  }

  @Override
  public void end(boolean interrupted) {
    // Runs whether the path finished or was interrupted, so the robot never keeps driving.
    drivetrain.stop();
  }
}
