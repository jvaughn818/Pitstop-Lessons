// Pitstop training lesson: Full Robot (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Field.kPickupPose;
import static first.robot.Constants.Field.kScoringPose;
import static first.robot.Constants.Path.kMaxAccelerationMetersPerSecondSquared;
import static first.robot.Constants.Positions.kIntakeArmDegrees;
import static first.robot.Constants.Positions.kIntakeHeightMeters;
import static first.robot.Constants.Positions.kScoreArmDegrees;
import static first.robot.Constants.Positions.kScoreHeightMeters;
import static first.robot.Constants.Positions.kStowArmDegrees;
import static first.robot.Constants.Positions.kStowHeightMeters;

import first.robot.commands.FollowPath;
import first.robot.subsystems.Arm;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Elevator;
import first.robot.subsystems.Intake;
import java.util.List;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command), and RobotBase is in org.wpilib.framework.
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.framework.RobotBase;
// Changed in 2027: WPILib's math is under org.wpilib.math (was edu.wpi.first.math), and
// MathUtil moved into org.wpilib.math.util.
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
// Changed in 2027: DrivetrainSplineTrajectory and DrivetrainSplineTrajectoryGenerator (were
// Trajectory and TrajectoryGenerator).
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.UnitConversions;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the whole robot together. Read this file first: it shows every part of the robot, how the
 * driver controls it, and how the autos are built.
 *
 * <ul>
 *   <li><b>Subsystems</b>: {@link Drivetrain} (with its four {@code SwerveModule}s), {@link
 *       Elevator}, {@link Arm} and {@link Intake}. Each one owns its motors and hands out small
 *       commands like {@code moveTo(...)}, {@code intake()} and {@code eject()}.
 *   <li><b>Game-piece commands</b> are built here out of those small ones: {@code intakePiece()},
 *       {@code scorePiece()}, and the auto steps {@code scorePreload()}, {@code driveToPickup()}
 *       and {@code driveToGoalAndScore()}.
 *   <li><b>Triggers</b> start commands: controller buttons, and one {@link Trigger} on the intake's
 *       sensor that scores a piece the moment the robot lets go of it.
 * </ul>
 *
 * <p>This is the file to change when you add a button or a new auto.
 */
public class RobotContainer {
  // One of each subsystem, created once and shared by every command that uses it.
  private final Drivetrain drivetrain = new Drivetrain();
  private final Elevator elevator = new Elevator();
  private final Arm arm = new Arm();
  private final Intake intake = new Intake();
  // Not subsystems: the simulated game and the mechanism drawing. They own no motors.
  private final GameField field = new GameField();
  private final MechanismView view = new MechanismView();
  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);
  // The list of autonomous routines shown in the Driver Station's Auto tab.
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private final Selectable<Command> autoChooser = new Selectable<>();

  public RobotContainer() {
    configureGame();
    configureDriving();
    configureButtons();
    configureAutos();
  }

  // ---------------------------------------------------------------------------------------------
  // Positions: the elevator and the arm move together. Each command finishes when both get there.

  // Commands.parallel runs both at once and finishes when the slower one does. Each call builds a
  // fresh command, so a button and an auto can use the same position without getting in each
  // other's way.
  private Command moveTo(double heightMeters, double armDegrees) {
    return Commands.parallel(elevator.moveTo(heightMeters), arm.moveTo(armDegrees));
  }

  private Command stow() {
    return moveTo(kStowHeightMeters, kStowArmDegrees);
  }

  private Command intakePosition() {
    return moveTo(kIntakeHeightMeters, kIntakeArmDegrees);
  }

  private Command scorePosition() {
    return moveTo(kScoreHeightMeters, kScoreArmDegrees);
  }

  // Close enough to the intake position to grab a piece: elevator near the bottom (within 5 cm)
  // and the arm within 10 degrees of its intake angle. The arm reports radians, so convert.
  private boolean atIntakePosition() {
    return elevator.getHeightMeters() < kIntakeHeightMeters + 0.05
        && Math.abs(arm.getAngleRadians() - UnitConversions.degreesToRadians(kIntakeArmDegrees))
            < UnitConversions.degreesToRadians(10.0);
  }

  // Raised enough to score: within 10 cm of the score height, and the arm no more than 10 degrees
  // short of its score angle.
  private boolean atScorePosition() {
    return elevator.getHeightMeters() > kScoreHeightMeters - 0.1
        && arm.getAngleRadians() > UnitConversions.degreesToRadians(kScoreArmDegrees - 10.0);
  }

  // ---------------------------------------------------------------------------------------------
  // Actions built from the subsystems' own commands.

  /** Lower the arm, run the rollers until we have a piece, then stow. */
  private Command intakePiece() {
    // intake.intake() ends as soon as the beam breaks. parallel() waits for that and for the arm
    // to reach the intake position; andThen() then stows.
    return Commands.parallel(intakePosition(), intake.intake()).andThen(stow());
  }

  /** Push the piece out, then stow. It only counts if the robot is at the goal and raised. */
  private Command scorePiece() {
    // eject() ends when the beam is clear again, so stow() waits until the piece is really gone.
    return intake.eject().andThen(stow());
  }

  /** The simulated game: what the intake can reach, and whether a released piece scores. */
  private void configureGame() {
    // The intake asks this every loop in simulation. A piece is "in reach" only when the robot is
    // at the loading station AND the arm is down.
    intake.setPieceInReach(() -> field.atPickup(drivetrain.getPose()) && atIntakePosition());

    // A Trigger runs a command when a condition changes. Here: the moment the robot lets go of a
    // piece, decide whether it scored. onFalse fires once, when hasPiece goes from true to false.
    new Trigger(intake::hasPiece)
        .onFalse(
            Commands.runOnce(
                () -> field.recordShot(field.atGoal(drivetrain.getPose()) && atScorePosition())));
  }

  /**
   * Left stick drives (W A S D on the keyboard), right stick left/right spins (arrow keys). View (R
   * key; called Back before 2027) makes the current direction "forward".
   */
  private void configureDriving() {
    // The default command runs whenever no other command needs the drivetrain, so the sticks
    // drive in Teleop and an auto path takes over when it starts.
    // Pushing a stick forward reads as negative Y, so flip the signs: forward is +x, left is +y,
    // and counterclockwise is a positive spin. The deadband ignores tiny stick drift, then the
    // -1..1 stick value is scaled to a real speed in m/s (or rad/s for spinning).
    // These are lambdas (() -> ...), so the sticks are read fresh every loop, not once at boot.
    // TRY IT: scale these speeds down while elevator.getHeightMeters() is high, so a tall robot
    // doesn't tip.
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband) * kMaxSpeedMetersPerSecond,
            () -> -MathUtil.applyDeadband(driver.getLeftX(), kDeadband) * kMaxSpeedMetersPerSecond,
            () ->
                -MathUtil.applyDeadband(driver.getRightX(), kDeadband)
                    * kMaxAngularSpeedRadiansPerSecond,
            () -> true));

    // runOnce without the drivetrain as a requirement, so it doesn't interrupt driving.
    // Changed in 2027: the Xbox Back button is view() (was back()); Start is menu().
    driver.view().onTrue(Commands.runOnce(drivetrain::resetHeading));
  }

  /**
   * Hold the right trigger (O key) to intake. Y (I) raises to score, the left trigger (Q) lets go
   * of the piece, and A (K) stows.
   *
   * <p>These commands use the elevator, arm and intake but not the drivetrain, so the driver can
   * keep driving while they run. A new button press interrupts whatever was using the same
   * subsystems.
   */
  private void configureButtons() {
    // whileTrue cancels the command when the trigger is let go; onFalse then stows the arm.
    driver.rightTrigger().whileTrue(intakePiece()).onFalse(stow());
    driver.y().onTrue(scorePosition());
    driver.leftTrigger().onTrue(scorePiece());
    driver.a().onTrue(stow());
    // TRY IT: bind driver.rightBumper() (U key) to drive to the goal by itself: a followPath()
    // from drivetrain.getPose() to kScoringPose, wrapped in Commands.defer(...) so the path is
    // made when you press the button, not when the robot boots.
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", Commands.none());
    autoChooser.add("Score preload", scorePreload().andThen(stow()));
    // Commands.sequence runs each step after the one before it finishes.
    // TRY IT: add a "Three pieces" auto with one more driveToPickup() and driveToGoalAndScore().
    autoChooser.add(
        "Two pieces", Commands.sequence(scorePreload(), driveToPickup(), driveToGoalAndScore()));
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** Drive to the goal while raising the elevator and arm, then score the preloaded piece. */
  private Command scorePreload() {
    // The path needs only the drivetrain and scorePosition() only the elevator and arm, so they
    // can run in parallel. The piece is let go once both have finished.
    return Commands.parallel(
            followPath(
                kStartingPose,
                List.of(),
                // Changed in 2027: Rotation2d's constants are ZERO, CCW_90DEG and CW_90DEG (were
                // kZero, kCCW_90deg and kCW_90deg). k180deg kept its name. A path's rotations are
                // directions of travel in field coordinates: 180 degrees is toward red.
                new Pose2d(kScoringPose.getTranslation(), Rotation2d.k180deg),
                kScoringPose.getRotation()),
            scorePosition())
        .andThen(intake.eject());
  }

  /** Drive to the loading station, turning to face it, with the arm down; then pick up a piece. */
  private Command driveToPickup() {
    // Stow first so the arm is tucked in while the robot drives, then lower it to the intake
    // position before the robot arrives.
    return Commands.parallel(
            followPath(
                new Pose2d(kScoringPose.getTranslation(), Rotation2d.CCW_90DEG),
                // The (4.3, 1.5) waypoint bends the path around the middle of the field. The trip
                // back in driveToGoalAndScore() shares it.
                // TRY IT: if a path looks odd after you move kScoringPose, move this waypoint.
                List.of(new Translation2d(4.3, 1.5)),
                new Pose2d(kPickupPose.getTranslation(), Rotation2d.ZERO),
                kPickupPose.getRotation()),
            stow().andThen(intakePosition()))
        // Give up after 2 seconds rather than sit there if the robot missed the piece.
        .andThen(intake.intake().withTimeout(2.0));
  }

  /** Drive back to the goal while raising, score, and stow. */
  private Command driveToGoalAndScore() {
    return Commands.parallel(
            followPath(
                new Pose2d(kPickupPose.getTranslation(), Rotation2d.k180deg),
                List.of(new Translation2d(4.3, 1.5)),
                new Pose2d(kScoringPose.getTranslation(), Rotation2d.CW_90DEG),
                kScoringPose.getRotation()),
            stow().andThen(scorePosition()))
        .andThen(scorePiece());
  }

  /**
   * Make a path from {@code start} through {@code waypoints} to {@code end}, and a command that
   * follows it while facing {@code heading}. The poses' rotations are the direction of travel at
   * the start and end, not which way the robot faces.
   */
  private Command followPath(
      Pose2d start, List<Translation2d> waypoints, Pose2d end, Rotation2d heading) {
    // The path's speed limits, plus the kinematics so no single wheel is asked to go too fast.
    TrajectoryConfig config =
        new TrajectoryConfig(
                Constants.Path.kMaxSpeedMetersPerSecond, kMaxAccelerationMetersPerSecondSquared)
            .setKinematics(drivetrain.getKinematics());
    // The path is worked out here, once, when the robot boots: a smooth curve through the points,
    // with a time, position and speed for every moment of it.
    // Changed in 2027: DrivetrainSplineTrajectoryGenerator.generate() (was
    // TrajectoryGenerator.generateTrajectory()).
    DrivetrainSplineTrajectory trajectory =
        DrivetrainSplineTrajectoryGenerator.generate(start, waypoints, end, config);
    return new FollowPath(drivetrain, trajectory, heading);
  }

  /** Called every loop by {@link Robot}. */
  public void robotPeriodic() {
    view.update(elevator, arm, intake);
    field.update();
  }

  /**
   * The routine picked in the Auto tab. Each run starts from the same spot on the field, holding a
   * preloaded piece.
   */
  public Command getAutonomousCommand() {
    // Requiring the drivetrain makes sure nothing else is driving while the pose is reset.
    return Commands.runOnce(
            () -> {
              drivetrain.resetPose(kStartingPose);
              // Only the simulator needs a pretend piece; a real robot has one loaded by hand.
              if (RobotBase.isSimulation()) {
                intake.simulatePreload();
              }
            },
            drivetrain)
        // A command can only be scheduled once. asProxy() lets the same routine run again the
        // next time Auto is enabled.
        .andThen(autoChooser.getSelected().asProxy());
  }
}
