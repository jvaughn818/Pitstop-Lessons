// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Positions.kIntakeArmDegrees;
import static first.robot.Constants.Positions.kIntakeHeightMeters;
import static first.robot.Constants.Positions.kScoreArmDegrees;
import static first.robot.Constants.Positions.kScoreHeightMeters;
import static first.robot.Constants.Positions.kStowArmDegrees;
import static first.robot.Constants.Positions.kStowHeightMeters;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import first.robot.subsystems.Arm;
import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Elevator;
import first.robot.subsystems.Intake;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command), and RobotBase is in org.wpilib.framework.
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.framework.RobotBase;
// Changed in 2027: WPILib's math is under org.wpilib.math (was edu.wpi.first.math), and
// MathUtil moved into org.wpilib.math.util.
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the whole robot together: four subsystems, the driver's controls, and the named commands
 * that PathPlanner autos use to pick up and score game pieces. Read this file first.
 *
 * <p>The autos themselves are drawn in the PathPlanner tab, not written here. This file gives
 * PathPlanner the commands it can call by name, and puts its autos in the Driver Station's Auto
 * tab.
 *
 * <ul>
 *   <li><b>Subsystems</b>: {@link Drivetrain}, {@link Elevator}, {@link Arm} and {@link Intake}.
 *       Each owns its motors and hands out commands.
 *   <li><b>Named commands</b>: Java commands registered under a name, so a PathPlanner file can ask
 *       for "Score" without knowing any Java.
 *   <li><b>Autos</b>: each {@code .auto} file in {@code src/main/deploy/pathplanner/autos/}
 *       becomes one command, built by PathPlanner's {@link AutoBuilder}.
 * </ul>
 */
public class RobotContainer {
  // One of each subsystem, created once and shared by every command that uses it. The
  // Drivetrain's constructor also configures AutoBuilder, so it must exist before the autos load.
  private final Drivetrain drivetrain = new Drivetrain();
  private final Elevator elevator = new Elevator();
  private final Arm arm = new Arm();
  private final Intake intake = new Intake();
  // Not subsystems: the simulated game and the drawing for AdvantageScope.
  private final GameField field = new GameField();
  private final MechanismView view = new MechanismView();
  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);
  // Filled in by configureAutos(), from PathPlanner's files.
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private Selectable<Command> autoChooser;

  public RobotContainer() {
    configureGame();
    configureDriving();
    configureButtons();
    registerNamedCommands();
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
        && Math.abs(arm.getAngleRadians() - Units.degreesToRadians(kIntakeArmDegrees))
            < Units.degreesToRadians(10.0);
  }

  // Raised enough to score: within 10 cm of the score height, and the arm no more than 10 degrees
  // short of its score angle.
  private boolean atScorePosition() {
    return elevator.getHeightMeters() > kScoreHeightMeters - 0.1
        && arm.getAngleRadians() > Units.degreesToRadians(kScoreArmDegrees - 10.0);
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
  }

  /**
   * Commands PathPlanner can run by name. An auto (a .auto file) runs them between paths, and a
   * path's event markers run them while the robot drives. The names must match the PathPlanner tab
   * exactly, including capitals and spaces.
   *
   * <p>Where each name is used in {@code src/main/deploy/pathplanner/}:
   *
   * <ul>
   *   <li>{@code ScorePosition}: the "Raise" event marker in Start to Goal and Pickup to Goal.
   *   <li>{@code IntakePosition}: the "Lower arm" event marker in Goal to Pickup.
   *   <li>{@code Stow}: the end of both autos, and a marker at the start of Pickup to Goal.
   *   <li>{@code Intake} and {@code Score}: steps between paths in the autos.
   * </ul>
   */
  private void registerNamedCommands() {
    // TRY IT: in PathPlanner, move the "Raise" marker in Pickup to Goal to the very end, and see
    // how much slower the auto gets when the robot has to wait at the goal for this command.
    NamedCommands.registerCommand("ScorePosition", scorePosition());
    NamedCommands.registerCommand("IntakePosition", intakePosition());
    NamedCommands.registerCommand("Stow", stow());
    // Give up after 2 seconds rather than sit there if the robot missed the piece.
    // TRY IT: after adding a 1 m/s constraint zone near the loading station in PathPlanner, raise
    // this timeout if the robot starts missing the piece.
    NamedCommands.registerCommand("Intake", intake.intake().withTimeout(2.0));
    // Ends as soon as the piece is out, so the auto moves straight on to its next step.
    NamedCommands.registerCommand("Score", intake.eject());
  }

  /**
   * Puts every auto in the PathPlanner tab into the Driver Station's Auto tab. Pick one there, then
   * enable Auto. A new auto shows up after Restart.
   */
  private void configureAutos() {
    if (AutoBuilder.isConfigured()) {
      // Reads every .auto file in src/main/deploy/pathplanner/autos/ and builds a command for
      // each, named after the file ("Two Pieces.auto" becomes "Two Pieces"). The files are read
      // once, here, when the robot starts; that is why a change needs Restart.
      // TRY IT: duplicate Two Pieces in PathPlanner as "Three Pieces"; it appears here after
      // Restart, with no code change.
      // Changed in 2027: buildAutoChooser() returns a Selectable (was a SendableChooser).
      autoChooser = AutoBuilder.buildAutoChooser();
    } else {
      // The Drivetrain couldn't load PathPlanner's settings (the console says why).
      // Changed in 2027: addDefault() (was setDefaultOption()).
      autoChooser = new Selectable<>();
      autoChooser.addDefault("None", Commands.none());
    }
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** Called every loop by {@link Robot}. */
  public void robotPeriodic() {
    view.update(elevator, arm, intake);
    field.update();
  }

  /**
   * The auto picked in the Auto tab, holding a preloaded piece. PathPlanner autos move the robot to
   * the start of their first path ("Reset odometry" in the auto's settings).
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
