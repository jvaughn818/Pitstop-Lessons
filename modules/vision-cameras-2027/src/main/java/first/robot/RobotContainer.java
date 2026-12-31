// Pitstop training lesson: Vision: Two Cameras (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: the robot package is first.robot (was frc.robot).
package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;

import first.robot.subsystems.Drivetrain;
import first.robot.subsystems.Vision;
// Changed in 2027: the command library is org.wpilib.command2 (was edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
// Changed in 2027: geometry is in org.wpilib.math.geometry (was edu.wpi.first.math.geometry).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
// Changed in 2027: org.wpilib.math.util.MathUtil (was edu.wpi.first.math.MathUtil).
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
 *   <li><b>Subsystems</b>: the {@link Drivetrain} (four swerve modules and the pose estimator) and
 *       {@link Vision} (the front and back cameras). Vision never moves anything; it only hands
 *       measurements to the drivetrain.
 *   <li><b>Commands</b>: driving with the sticks (the drivetrain's default command), the button
 *       actions, and the autonomous routines.
 *   <li><b>Triggers</b>: controller buttons; {@code onTrue} means "start this command when the
 *       button is pressed".
 * </ul>
 */
public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();

  // Both cameras feed the drivetrain's pose estimator. In simulation they also get the robot's
  // true position, to work out what a real camera would see from there. The two arguments are method
  // references: "ask the drivetrain for this" and "give the measurement to the drivetrain".
  private final Vision vision =
      new Vision(drivetrain::getSimulatedTruePose, drivetrain::addVisionMeasurement);
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  // Changed in 2027: Selectable<Command> (was SendableChooser<Command>).
  private final Selectable<Command> autoChooser = new Selectable<>();

  // Flipped by the B button. Field-relative: "forward" on the stick is always away from your
  // alliance wall, whichever way the robot faces. Robot-relative: "forward" is the robot's front.
  private boolean fieldRelative = true;

  public RobotContainer() {
    configureDriving();
    configureAutos();
  }

  /**
   * Left stick drives (W A S D on the keyboard), right stick left/right spins (arrow keys). A (K
   * key) makes the current direction "forward"; B (L key) switches between field-relative and
   * robot-relative driving. X (J key) tells the robot it's 1 m from where it really is, to watch
   * vision correct it.
   */
  private void configureDriving() {
    // The default command runs whenever no other command is using the drivetrain, so the sticks
    // drive in Teleop. The suppliers (the () -> ... lambdas) are read again every loop.
    // Pushing a stick forward reads as negative Y, so flip the signs: forward is +x, left is +y,
    // and counterclockwise is a positive spin. Stick values run -1 to 1, so multiplying by the
    // top speed turns them into meters per second (and radians per second for the spin).
    drivetrain.setDefaultCommand(
        drivetrain.driveCommand(
            () -> -MathUtil.applyDeadband(driver.getLeftY(), kDeadband) * kMaxSpeedMetersPerSecond,
            () -> -MathUtil.applyDeadband(driver.getLeftX(), kDeadband) * kMaxSpeedMetersPerSecond,
            () ->
                -MathUtil.applyDeadband(driver.getRightX(), kDeadband)
                    * kMaxAngularSpeedRadiansPerSecond,
            () -> fieldRelative));

    // runOnce: do this one thing, then the command ends straight away.
    driver.a().onTrue(Commands.runOnce(drivetrain::resetHeading));
    driver.b().onTrue(Commands.runOnce(() -> fieldRelative = !fieldRelative));
    // Move the robot's *belief* 1 m toward the blue wall (+x), heading unchanged. The real robot
    // does not move. Odometry alone would stay 1 m off forever; vision pulls it back when either
    // camera can see a tag.
    driver
        .x()
        .onTrue(
            Commands.runOnce(
                () ->
                    drivetrain.resetPose(
                        new Pose2d(
                            drivetrain.getPose().getTranslation().plus(new Translation2d(1.0, 0.0)),
                            drivetrain.getPose().getRotation()))));
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    autoChooser.addDefault("Do nothing", Commands.none());
    autoChooser.add("Drive forward 2 m", driveFor(1.0, 0.0, 0.0, 2.0));
    autoChooser.add("Drive a square", square());
    // Only swerve can do this: drive in a straight line while spinning.
    autoChooser.add("Spin while driving", driveFor(1.0, 0.0, Math.PI, 3.0));
    // Long enough for wheel odometry (the orange ghost) to drift well away from the truth.
    autoChooser.add("Four laps", Commands.sequence(square(), square(), square(), square()));
    // The same laps with the robot turned around: the front camera faces away from the tags it
    // saw, so the back camera does the correcting. pi rad/s for 1 s is a half turn.
    autoChooser.add(
        "Turn around, then four laps",
        Commands.sequence(
            driveFor(0.0, 0.0, Math.PI, 1.0), square(), square(), square(), square()));
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish() (was SmartDashboard.putData()).
    Tunables.publish("Auto choices", autoChooser);
  }

  /** One lap of a 1.5 m square, without turning. */
  private Command square() {
    // Each side is 1 m/s for 1.5 s. The wheels report 1.5 m, but they slip, so the real robot
    // goes a little less: that difference is the drift vision has to fix.
    return Commands.sequence(
        driveFor(1.0, 0.0, 0.0, 1.5),
        driveFor(0.0, 1.0, 0.0, 1.5),
        driveFor(-1.0, 0.0, 0.0, 1.5),
        driveFor(0.0, -1.0, 0.0, 1.5));
  }

  /** Drive field-relative at a fixed speed for some seconds, then stop. */
  // Changed in 2027: the parameters are vx, vy and omega, matching ChassisVelocities' fields
  // (were xMps, yMps and omegaRadPerSec). Units are still m/s and rad/s.
  private Command driveFor(double vx, double vy, double omega, double seconds) {
    // run() repeats every loop and never ends by itself; withTimeout() ends it after `seconds`.
    // Then runOnce() stops the wheels, so the next step starts from rest.
    return drivetrain
        .run(() -> drivetrain.drive(vx, vy, omega, true))
        .withTimeout(seconds)
        .andThen(drivetrain.runOnce(drivetrain::stop));
  }

  /** The routine picked in the Auto tab. Each run starts from the same spot on the field. */
  public Command getAutonomousCommand() {
    // Put the simulated robot back at the start first, so every run is the same test.
    // A command can only be scheduled once. asProxy() wraps it so the same routine can run again
    // the next time Auto is enabled.
    return Commands.runOnce(() -> drivetrain.simulatePlacingRobot(kStartingPose), drivetrain)
        .andThen(autoChooser.getSelected().asProxy());
  }
}
