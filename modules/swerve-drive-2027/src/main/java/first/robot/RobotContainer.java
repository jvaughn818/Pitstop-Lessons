// Pitstop training lesson: Swerve Drive (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;

import first.robot.subsystems.Drivetrain;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
// Changed in 2027: MathUtil is in org.wpilib.math.util (was edu.wpi.first.math).
import org.wpilib.math.util.MathUtil;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot and how the
 * driver controls it.
 *
 * <ul>
 *   <li>The one <b>subsystem</b> is the {@link Drivetrain}. It owns the four swerve modules and
 *       knows how to turn "drive this way" into what each wheel does.
 *   <li><b>Commands</b> are actions ("drive with the sticks", "drive forward for 2 seconds"). The
 *       drivetrain hands them out, and this class combines them into autos.
 *   <li><b>Triggers</b> start commands. Here they are controller buttons; {@code onTrue} means
 *       "start this command when the button is pressed".
 * </ul>
 *
 * <p>This is the file to change when you add a button or a new auto.
 */
public class RobotContainer {
  // Created once and shared by every command that uses it.
  private final Drivetrain drivetrain = new Drivetrain();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private final Selectable<Command> autoChooser = new Selectable<>();

  // Field-relative: "forward" on the stick is away from your driver station wall. Robot-relative:
  // "forward" is wherever the robot's front points. The B button flips this.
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
    // A default command runs whenever nothing else is using the drivetrain, so the sticks drive
    // the robot in Teleop, and an auto takes over without a fight while it runs.
    //
    // Each input is a lambda (() -> ...), not a number: the command calls it every 20 ms to read
    // the stick as it is right now. The stick gives -1 to 1; the deadband zeroes tiny values, and
    // multiplying by the top speed turns it into meters per second or radians per second.
    //
    // Pushing a stick forward reads as negative Y, so flip the signs: forward is +x, left is +y,
    // and counterclockwise is a positive spin.
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband) * kMaxSpeedMetersPerSecond,
            () -> -MathUtil.applyDeadband(driver.getLeftX(), kDeadband) * kMaxSpeedMetersPerSecond,
            () ->
                -MathUtil.applyDeadband(driver.getRightX(), kDeadband)
                    * kMaxAngularSpeedRadiansPerSecond,
            () -> fieldRelative));

    // Commands.runOnce does one thing and ends straight away. These two don't list the
    // drivetrain as a requirement, so they run alongside the driving command without
    // interrupting it.
    driver.a().onTrue(Commands.runOnce(drivetrain::resetHeading));
    driver.b().onTrue(Commands.runOnce(() -> fieldRelative = !fieldRelative));
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", Commands.none());
    autoChooser.add("Drive forward 2 m", driveFor(1.0, 0.0, 0.0, 2.0));
    // Commands.sequence runs each leg after the one before ends. 1 m/s for 1.5 s is 1.5 m a side.
    // The robot never turns: swerve can drive sideways and backwards just as easily as forwards.
    autoChooser.add(
        "Drive a square",
        Commands.sequence(
            driveFor(1.0, 0.0, 0.0, 1.5),
            driveFor(0.0, 1.0, 0.0, 1.5),
            driveFor(-1.0, 0.0, 0.0, 1.5),
            driveFor(0.0, -1.0, 0.0, 1.5)));
    // Only swerve can do this: drive in a straight line while spinning. Math.PI rad/s is half a
    // turn per second. Because driveFor is field-relative, the path stays straight even though
    // the robot's front keeps changing.
    autoChooser.add("Spin while driving", driveFor(1.0, 0.0, Math.PI, 3.0));
    // TRY IT: add a "Drive a triangle" auto here: three legs with Commands.sequence and driveFor.
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish("Auto choices", ...) (was
    // SmartDashboard.putData("Auto Choices", ...)).
    Tunables.publish("Auto choices", autoChooser);
  }

  /**
   * Drive field-relative at a fixed speed for some seconds, then stop.
   *
   * <p>{@code run(...)} repeats every 20 ms and never ends on its own; {@code withTimeout} ends it
   * after {@code seconds}. Speeds are in meters per second (vx forward, vy left) and radians per
   * second (omega, counterclockwise positive).
   */
  // Changed in 2027: the parameters are vx, vy and omega, matching ChassisVelocities (were
  // xMps, yMps and omegaRadPerSec).
  private Command driveFor(double vx, double vy, double omega, double seconds) {
    return drivetrain
        .run(() -> drivetrain.drive(vx, vy, omega, true))
        .withTimeout(seconds)
        .andThen(drivetrain.runOnce(drivetrain::stop));
  }

  /** The routine picked in the Auto tab. Each run starts from the same spot on the field. */
  public Command getAutonomousCommand() {
    // Reset odometry to the starting pose first, so every run begins from the same place and
    // field-relative "forward" points down the field.
    // A command can only be scheduled once. asProxy() wraps it so the same routine can run again
    // the next time Auto is enabled.
    return Commands.runOnce(() -> drivetrain.resetPose(kStartingPose), drivetrain)
        .andThen(autoChooser.getSelected().asProxy());
  }
}
