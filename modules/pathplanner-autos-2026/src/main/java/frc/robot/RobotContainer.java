// Pitstop training lesson: PathPlanner Autos (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import static frc.robot.Constants.Controls.kDeadband;
import static frc.robot.Constants.Controls.kDriverControllerPort;
import static frc.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Drive.kStartingPose;
import static frc.robot.Constants.Positions.kIntakeArmDegrees;
import static frc.robot.Constants.Positions.kIntakeHeightMeters;
import static frc.robot.Constants.Positions.kScoreArmDegrees;
import static frc.robot.Constants.Positions.kScoreHeightMeters;
import static frc.robot.Constants.Positions.kStowArmDegrees;
import static frc.robot.Constants.Positions.kStowHeightMeters;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Elevator;
import frc.robot.subsystems.Intake;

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
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);
  // Filled in by configureAutos(), from PathPlanner's files.
  private SendableChooser<Command> autoChooser;

  public RobotContainer() {
    configureGame();
    configureDriving();
    configureButtons();
    // Named commands first: PathPlanner looks them up when it loads the autos.
    registerNamedCommands();
    configureAutos();
  }

  // ---------------------------------------------------------------------------------------------
  // Positions: the elevator and the arm move together. Each command finishes when both get there.

  // Commands.parallel runs both at once and finishes when the slower one does.
  private Command moveTo(double heightMeters, double armDegrees) {
    return Commands.parallel(elevator.moveTo(heightMeters), arm.moveTo(armDegrees));
  }

  // Each call builds a fresh command, so a button, an auto and an event marker can all use the
  // same position without sharing one command object.
  private Command stow() {
    return moveTo(kStowHeightMeters, kStowArmDegrees);
  }

  private Command intakePosition() {
    return moveTo(kIntakeHeightMeters, kIntakeArmDegrees);
  }

  private Command scorePosition() {
    return moveTo(kScoreHeightMeters, kScoreArmDegrees);
  }

  // "Close enough" checks for the simulated game: within 5 cm and 10 degrees of the intake
  // position, or near the top and tilted up for scoring.
  private boolean atIntakePosition() {
    return elevator.getHeightMeters() < kIntakeHeightMeters + 0.05
        && Math.abs(arm.getAngleRadians() - Units.degreesToRadians(kIntakeArmDegrees))
            < Units.degreesToRadians(10.0);
  }

  private boolean atScorePosition() {
    return elevator.getHeightMeters() > kScoreHeightMeters - 0.1
        && arm.getAngleRadians() > Units.degreesToRadians(kScoreArmDegrees - 10.0);
  }

  // ---------------------------------------------------------------------------------------------
  // Actions built from the subsystems' own commands.

  /** Lower the arm, run the rollers until we have a piece, then stow. */
  private Command intakePiece() {
    // parallel(...) ends when both finish: the arm is down AND the intake has a piece.
    return Commands.parallel(intakePosition(), intake.intake()).andThen(stow());
  }

  /** Push the piece out, then stow. It only counts if the robot is at the goal and raised. */
  private Command scorePiece() {
    return intake.eject().andThen(stow());
  }

  /** The simulated game: what the intake can reach, and whether a released piece scores. */
  private void configureGame() {
    intake.setPieceInReach(() -> field.atPickup(drivetrain.getPose()) && atIntakePosition());

    // A Trigger runs a command when a condition changes. Here: the moment the robot lets go of a
    // piece, decide whether it scored.
    new Trigger(intake::hasPiece)
        .onFalse(
            Commands.runOnce(
                () -> field.recordShot(field.atGoal(drivetrain.getPose()) && atScorePosition())));
  }

  /**
   * Left stick drives (W A S D on the keyboard), right stick left/right spins (arrow keys). Back (R
   * key) makes the current direction "forward".
   */
  private void configureDriving() {
    // Pushing a stick forward reads as negative Y, so flip the signs: forward is +x, left is +y,
    // and counterclockwise is a positive spin.
    // The default command runs whenever nothing else uses the drivetrain. A PathPlanner path
    // requires the drivetrain, so joystick driving pauses while one runs.
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband) * kMaxSpeedMetersPerSecond,
            () -> -MathUtil.applyDeadband(driver.getLeftX(), kDeadband) * kMaxSpeedMetersPerSecond,
            () ->
                -MathUtil.applyDeadband(driver.getRightX(), kDeadband)
                    * kMaxAngularSpeedRadiansPerSecond,
            () -> true));

    driver.back().onTrue(Commands.runOnce(drivetrain::resetHeading));
  }

  /**
   * Hold the right trigger (O key) to intake. Y (I) raises to score, the left trigger (Q) lets go
   * of the piece, and A (K) stows.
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
      autoChooser = AutoBuilder.buildAutoChooser();
    } else {
      // The Drivetrain couldn't load PathPlanner's settings (the console says why).
      autoChooser = new SendableChooser<>();
      autoChooser.setDefaultOption("None", Commands.none());
    }
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    SmartDashboard.putData("Auto Choices", autoChooser);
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
    return Commands.runOnce(
            () -> {
              drivetrain.resetPose(kStartingPose);
              // In a real match a person loads the piece. In simulation, pretend they did.
              if (RobotBase.isSimulation()) {
                intake.simulatePreload();
              }
            },
            drivetrain)
        // asProxy() lets the same routine run again the next time Auto is enabled.
        .andThen(autoChooser.getSelected().asProxy());
  }
}
