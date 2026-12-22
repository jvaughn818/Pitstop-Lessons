// Pitstop training lesson: Swerve Paths (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: package first.robot (was frc.robot).
package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Path.kMaxAccelerationMetersPerSecondSquared;
import static first.robot.Constants.Drive.kStartingPose;

import first.robot.commands.FollowPath;
import first.robot.subsystems.Drivetrain;
import java.util.List;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
// Changed in 2027: the math classes are in org.wpilib.math (was edu.wpi.first.math), and
// trajectories are DrivetrainSplineTrajectory and DrivetrainSplineTrajectoryGenerator (were
// Trajectory and TrajectoryGenerator).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.math.util.MathUtil;
// Changed in 2027: Selectable and Tunables in org.wpilib.tunable (were SendableChooser and
// SmartDashboard in edu.wpi.first.wpilibj.smartdashboard).
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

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
  // Changed in 2027: Selectable (was SendableChooser).
  private final Selectable<Command> autoChooser = new Selectable<>();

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
   * <p>Field coordinates, in meters from the field's center: +x runs toward the blue driver station
   * wall, so a blue driver drives "forward" along -x, and +y runs to the blue driver's right. The
   * robot starts at (6.3, 0), facing red (180 degrees). Changed in 2027: the origin was the blue
   * corner, with +x away from the blue wall.
   */
  private void configureAutos() {
    // Changed in 2027: addDefault and add (were setDefaultOption and addOption).
    autoChooser.addDefault("Do nothing", Commands.none());

    // An S through two points, facing forward the whole way. The curve bends through (4.8, -1)
    // and (3.3, 1), then ends at (1.8, 0) driving straight ahead (180 degrees, toward red).
    // Changed in 2027: Rotation2d.k180deg and CW_90DEG (were k180deg and kCW_90deg).
    // TRY IT: copy this option, move the waypoints, and give it a new name.
    autoChooser.add(
        "S-curve",
        followPath(
            kStartingPose,
            List.of(new Translation2d(4.8, -1.0), new Translation2d(3.3, 1.0)),
            new Pose2d(1.8, 0.0, Rotation2d.k180deg),
            Rotation2d.k180deg));

    // The same path, but the robot turns to face the blue driver's left (-90 degrees) and drives
    // it sideways.
    autoChooser.add(
        "S-curve facing left",
        followPath(
            kStartingPose,
            List.of(new Translation2d(4.8, -1.0), new Translation2d(3.3, 1.0)),
            new Pose2d(1.8, 0.0, Rotation2d.k180deg),
            Rotation2d.CW_90DEG));

    // Out along the top and back along the bottom, driving backwards on the way home. A path's
    // rotation is the direction of travel, so the return leg starts and ends at 0 degrees (toward
    // blue). The heading stays 180 (facing red) on both legs, so the robot drives home backwards.
    // Commands.sequence runs the second path once the first one finishes.
    autoChooser.add(
        "There and back",
        Commands.sequence(
            followPath(
                kStartingPose,
                List.of(new Translation2d(4.3, -1.0)),
                new Pose2d(2.3, 0.0, Rotation2d.k180deg),
                Rotation2d.k180deg),
            followPath(
                new Pose2d(2.3, 0.0, Rotation2d.ZERO),
                List.of(new Translation2d(4.3, 1.0)),
                new Pose2d(kStartingPose.getTranslation(), Rotation2d.ZERO),
                Rotation2d.k180deg)));

    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish (was SmartDashboard.putData).
    Tunables.publish("Auto choices", autoChooser);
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
    // cruise, slow down, within the config. The result is a list of "be here at this time" samples.
    // Changed in 2027: DrivetrainSplineTrajectoryGenerator.generate (was
    // TrajectoryGenerator.generateTrajectory, returning a Trajectory).
    DrivetrainSplineTrajectory trajectory =
        DrivetrainSplineTrajectoryGenerator.generate(start, waypoints, end, config);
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
