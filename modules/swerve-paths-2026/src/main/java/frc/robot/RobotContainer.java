// Pitstop training lesson: Swerve Paths (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import static frc.robot.Constants.Controls.kDeadband;
import static frc.robot.Constants.Controls.kDriverControllerPort;
import static frc.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Path.kMaxAccelerationMetersPerSecondSquared;
import static frc.robot.Constants.Drive.kStartingPose;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.FollowPath;
import frc.robot.subsystems.Drivetrain;
import java.util.List;

/**
 * Wires the robot together: the drivetrain, the driver's controls, and the autonomous paths. Read
 * this file first.
 *
 * <ul>
 *   <li>The <b>subsystem</b> is the {@link Drivetrain}. It owns the four swerve modules.
 *   <li>The <b>default command</b> drives from the joysticks whenever nothing else is using the
 *       drivetrain, which is all of Teleop.
 *   <li>Each <b>auto</b> is a {@link FollowPath} command built from a trajectory, listed in the
 *       Driver Station's Auto tab. While it runs it uses the drivetrain, so the joystick command
 *       waits.
 * </ul>
 *
 * <p>This is the file to change when you add a button or a new path.
 */
public class RobotContainer {
  // The one drivetrain, shared by the joystick command and every path.
  private final Drivetrain drivetrain = new Drivetrain();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

  // Flipped by the B button. A plain field, so the drive command reads it fresh every loop.
  private boolean fieldRelative = true;

  public RobotContainer() {
    configureDriving();
    configureAutos();
  }

  /**
   * Left stick drives (W A S D on the keyboard), right stick left/right spins (arrow keys). A (K
   * key) makes the current direction "forward"; B (L key) switches between field-relative and
   * robot-relative driving.
   */
  private void configureDriving() {
    // Pushing a stick forward reads as negative Y, so flip the signs: forward is +x, left is +y,
    // and counterclockwise is a positive spin.
    // Each "() -> ..." is a lambda: the drive command calls it every loop to read the stick now,
    // instead of reading it once here. A stick gives -1 to 1, so multiplying by the top speed
    // turns it into meters per second (or radians per second for the spin).
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband) * kMaxSpeedMetersPerSecond,
            () -> -MathUtil.applyDeadband(driver.getLeftX(), kDeadband) * kMaxSpeedMetersPerSecond,
            () ->
                -MathUtil.applyDeadband(driver.getRightX(), kDeadband)
                    * kMaxAngularSpeedRadiansPerSecond,
            () -> fieldRelative));

    // runOnce makes a command that does one thing and ends straight away.
    driver.a().onTrue(Commands.runOnce(drivetrain::resetHeading));
    driver.b().onTrue(Commands.runOnce(() -> fieldRelative = !fieldRelative));
  }

  /**
   * Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto.
   *
   * <p>Field coordinates: x runs away from the blue driver station wall and y runs to the left,
   * both in meters from the blue alliance corner. The robot starts at (2, 4).
   */
  private void configureAutos() {
    autoChooser.setDefaultOption("Do nothing", Commands.none());

    // An S through two points, facing forward the whole way. The curve bends through (3.5, 5)
    // and (5, 3), then ends at (6.5, 4) driving straight ahead (0 degrees).
    // TRY IT: copy this option, move the waypoints, and give it a new name.
    autoChooser.addOption(
        "S-curve",
        followPath(
            kStartingPose,
            List.of(new Translation2d(3.5, 5.0), new Translation2d(5.0, 3.0)),
            new Pose2d(6.5, 4.0, Rotation2d.kZero),
            Rotation2d.kZero));

    // The same path, but the robot turns to face left (90 degrees) and drives it sideways.
    autoChooser.addOption(
        "S-curve facing left",
        followPath(
            kStartingPose,
            List.of(new Translation2d(3.5, 5.0), new Translation2d(5.0, 3.0)),
            new Pose2d(6.5, 4.0, Rotation2d.kZero),
            Rotation2d.kCCW_90deg));

    // Out along the top and back along the bottom, driving backwards on the way home. A path's
    // rotation is the direction of travel, so the return leg starts and ends at 180 degrees.
    // The heading stays 0 (facing forward) on both legs, so the robot drives home backwards.
    // Commands.sequence runs the second path once the first one finishes.
    autoChooser.addOption(
        "There and back",
        Commands.sequence(
            followPath(
                kStartingPose,
                List.of(new Translation2d(4.0, 5.0)),
                new Pose2d(6.0, 4.0, Rotation2d.kZero),
                Rotation2d.kZero),
            followPath(
                new Pose2d(6.0, 4.0, Rotation2d.k180deg),
                List.of(new Translation2d(4.0, 3.0)),
                new Pose2d(kStartingPose.getTranslation(), Rotation2d.k180deg),
                Rotation2d.kZero)));

    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    SmartDashboard.putData("Auto Choices", autoChooser);
  }

  /**
   * Make a path from {@code start} through {@code waypoints} to {@code end}, and a command that
   * follows it while facing {@code heading}. The poses' rotations are the direction of travel at
   * the start and end, not which way the robot faces.
   *
   * <p>The trajectory is worked out once, here, when the robot starts, not while the auto runs.
   */
  private Command followPath(
      Pose2d start, List<Translation2d> waypoints, Pose2d end, Rotation2d heading) {
    // The limits the path must respect. setKinematics also stops any single wheel being asked to
    // go faster than the path's top speed on the tight parts of a curve.
    TrajectoryConfig config =
        new TrajectoryConfig(
                Constants.Path.kMaxSpeedMetersPerSecond, kMaxAccelerationMetersPerSecondSquared)
            .setKinematics(drivetrain.getKinematics());
    // Fits a smooth curve (a spline) through the points, then plans the speed along it: speed up,
    // cruise, slow down, within the config. The result is a list of "be here at this time" states.
    Trajectory trajectory = TrajectoryGenerator.generateTrajectory(start, waypoints, end, config);
    return new FollowPath(drivetrain, trajectory, heading);
  }

  /** The routine picked in the Auto tab. Each run starts from the same spot on the field. */
  public Command getAutonomousCommand() {
    // The paths were planned from kStartingPose, so tell odometry the robot is there first.
    // Otherwise a second run would start the path from wherever the last one ended.
    // asProxy() lets the same routine run again the next time Auto is enabled.
    return Commands.runOnce(() -> drivetrain.resetPose(kStartingPose), drivetrain)
        .andThen(autoChooser.getSelected().asProxy());
  }
}
