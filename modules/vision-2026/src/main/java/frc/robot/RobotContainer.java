// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import static frc.robot.Constants.Controls.kDeadband;
import static frc.robot.Constants.Controls.kDriverControllerPort;
import static frc.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Drive.kStartingPose;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.subsystems.Drivetrain;
import frc.robot.subsystems.Vision;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot and how the
 * driver controls it.
 *
 * <ul>
 *   <li><b>Subsystems</b>: the {@link Drivetrain} (four swerve modules and the pose estimator) and
 *       {@link Vision} (the camera). Vision never moves anything; it only hands measurements to
 *       the drivetrain.
 *   <li><b>Commands</b>: driving with the sticks (the drivetrain's default command), the button
 *       actions, and the autonomous routines.
 *   <li><b>Triggers</b>: controller buttons; {@code onTrue} means "start this command when the
 *       button is pressed".
 * </ul>
 */
public class RobotContainer {
  private final Drivetrain drivetrain = new Drivetrain();

  // The camera feeds the drivetrain's pose estimator. In simulation it also gets the robot's true
  // position, to work out what a real camera would see from there. The two arguments are method
  // references: "ask the drivetrain for this" and "give the measurement to the drivetrain".
  private final Vision vision =
      new Vision(drivetrain::getSimulatedTruePose, drivetrain::addVisionMeasurement);
  private final CommandXboxController driver = new CommandXboxController(kDriverControllerPort);

  // The list of autonomous routines shown in the Driver Station's Auto tab.
  private final SendableChooser<Command> autoChooser = new SendableChooser<>();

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
    // Move the robot's *belief* 1 m toward the red wall (+x), heading unchanged. The real robot
    // does not move. Odometry alone would stay 1 m off forever; vision pulls it back when the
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
    autoChooser.setDefaultOption("Do nothing", Commands.none());
    autoChooser.addOption("Drive forward 2 m", driveFor(1.0, 0.0, 0.0, 2.0));
    autoChooser.addOption("Drive a square", square());
    // Only swerve can do this: drive in a straight line while spinning.
    autoChooser.addOption("Spin while driving", driveFor(1.0, 0.0, Math.PI, 3.0));
    // Long enough for wheel odometry (the orange ghost) to drift well away from the truth.
    autoChooser.addOption("Four laps", Commands.sequence(square(), square(), square(), square()));
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    SmartDashboard.putData("Auto Choices", autoChooser);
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
  private Command driveFor(double xMps, double yMps, double omegaRadPerSec, double seconds) {
    // run() repeats every loop and never ends by itself; withTimeout() ends it after `seconds`.
    // Then runOnce() stops the wheels, so the next step starts from rest.
    return drivetrain
        .run(() -> drivetrain.drive(xMps, yMps, omegaRadPerSec, true))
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
