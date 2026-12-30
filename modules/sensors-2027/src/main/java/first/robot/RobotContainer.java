// Pitstop training lesson: Sensors: Encoders, Gyro and Limit Switch (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kStartingPose;

import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Intake;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
// Changed in 2027: MathUtil is in org.wpilib.math.util (was edu.wpi.first.math).
import org.wpilib.math.util.MathUtil;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot, how the
 * driver controls it, and the autos that use the sensors.
 *
 * <ul>
 *   <li>The <b>{@link Drivetrain}</b> has the encoders and the gyro.
 *   <li>The <b>{@link Intake}</b> has the limit switch.
 *   <li>A <b>trigger</b> doesn't have to be a button. {@code new Trigger(intake::hasPiece)} is a
 *       trigger made from a sensor: it fires when the intake gets a piece.
 * </ul>
 */
public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();
  private final Intake intake = new Intake();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private final Selectable<Command> autoChooser = new Selectable<>();

  public RobotContainer() {
    configureDriving();
    configureSensorTriggers();
    configureAutos();
  }

  /**
   * Left stick up and down drives (W and S on the keyboard); right stick left and right turns
   * (the arrow keys). A (K key) runs the intake, B (L) ejects, X (J) turns 90 degrees left, and Y
   * (I) puts the robot back on its starting spot.
   */
  private void configureDriving() {
    // The default command runs whenever nothing else is using the drivetrain. Pushing a stick
    // forward or right reads as negative, so flip both: forward is positive, and a positive turn
    // is counterclockwise (left).
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband),
            () -> -MathUtil.applyDeadband(driver.getRightX(), kDeadband)));

    driver.a().onTrue(intake.intake());
    driver.b().onTrue(intake.eject());
    // Turning uses the drivetrain, so it interrupts stick driving; the sticks come back when the
    // turn is done.
    driver.x().onTrue(drivetrain.turnBy(90.0));
    driver.y().onTrue(Commands.runOnce(() -> drivetrain.resetPose(kStartingPose), drivetrain));
  }

  /** Triggers made from sensors instead of buttons. */
  private void configureSensorTriggers() {
    // onTrue runs the command each time hasPiece() goes from false to true. Watch the Console:
    // because hasPiece() is debounced, one pickup prints once.
    // TRY IT: change intake::hasPiece to intake::switchPressed (the raw switch). One pickup now
    // prints several times, once per bounce.
    new Trigger(intake::hasPiece).onTrue(Commands.print("Got a game piece!"));
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", Commands.none());
    // Encoders only: stops when the wheels have rolled 2 m.
    autoChooser.add("Drive 2 m", drivetrain.driveDistance(2.0));
    // Gyro only: stops when the robot faces 90 degrees to the left of where it started.
    autoChooser.add("Turn 90 degrees", drivetrain.turnBy(90.0));
    // Both, four times. Watch the solid robot and the ghost on the Field tab: they stay together
    // because the gyro, not the wheels, decides the heading.
    autoChooser.add(
        "Drive a square",
        Commands.sequence(
            drivetrain.driveDistance(1.5),
            drivetrain.turnBy(90.0),
            drivetrain.driveDistance(1.5),
            drivetrain.turnBy(90.0),
            drivetrain.driveDistance(1.5),
            drivetrain.turnBy(90.0),
            drivetrain.driveDistance(1.5),
            drivetrain.turnBy(90.0)));
    // All three sensors. Commands.parallel finishes when both parts have: the drive when the
    // encoders reach 1 m, the intake when the limit switch says it has a piece.
    autoChooser.add(
        "Grab a piece and back up",
        Commands.sequence(
            Commands.parallel(drivetrain.driveDistance(1.0), intake.intake()),
            drivetrain.driveDistance(-1.0)));
    // TRY IT: add a "Drive a triangle" auto: three 1.5 m sides and three 120 degree turns.
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** The routine picked in the Auto tab. Each run starts from the same spot on the field. */
  public Command getAutonomousCommand() {
    // A command can only be scheduled once. asProxy() wraps it so the same routine can run again
    // the next time Auto is enabled.
    return Commands.runOnce(() -> drivetrain.resetPose(kStartingPose), drivetrain)
        .andThen(autoChooser.getSelected().asProxy());
  }
}
