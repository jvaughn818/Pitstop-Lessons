// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import static first.robot.Constants.Controls.kDeadband;
import static first.robot.Constants.Controls.kDriverControllerPort;
import static first.robot.Constants.Drive.kMaxAngularSpeedRadiansPerSecond;
import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;

import first.robot.mechanisms.Drivetrain;
// Commands v3: everything comes from org.wpilib.command3. Commands v2 used org.wpilib.command2
// and its Commands factory class.
import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
// Changed in 2027: MathUtil is in org.wpilib.math.util (was edu.wpi.first.math).
import org.wpilib.math.util.MathUtil;
// Changed in 2027: Selectable and Tunables replace SendableChooser and SmartDashboard for the
// auto chooser.
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * Wires the robot together. Read this file first: it shows every part of the robot, how the
 * driver controls it, and the autonomous routines.
 *
 * <ul>
 *   <li>The one <b>mechanism</b> is the {@link Drivetrain}. It owns the four swerve modules and
 *       knows how to turn "drive this way" into what each wheel does.
 *   <li><b>Commands</b> are actions ("drive with the sticks", "drive forward for 2 seconds"). The
 *       drivetrain hands them out, and this class combines them into autos.
 *   <li><b>Triggers</b> start commands: controller buttons ({@code onTrue} means "start this
 *       command when the button is pressed"), and here also the robot's mode ({@link
 *       RobotModeTriggers}), which runs the auto.
 * </ul>
 *
 * <p>This is the file to change when you add a button or a new auto.
 */
public class RobotContainer {
  // Created once and shared by every command that uses it.
  private final Drivetrain drivetrain = new Drivetrain();

  // The driver's gamepad. "Command" in the name means its buttons can start commands directly.
  // Commands v3: the same controller class as v2, from org.wpilib.command3.button.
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

    // These two do one thing and end straight away. noRequirements(...) means they don't use the
    // drivetrain, so they run alongside the driving command without interrupting it.
    // Commands v3: Command.noRequirements(coroutine -> ...).named(...) (was Commands.runOnce(...)).
    driver
        .a()
        .onTrue(
            Command.noRequirements(coroutine -> drivetrain.resetHeading()).named("Reset heading"));
    driver
        .b()
        .onTrue(
            Command.noRequirements(coroutine -> fieldRelative = !fieldRelative)
                .named("Toggle field-relative"));
  }

  /** Autonomous routines. Pick one in the Driver Station's Auto tab, then enable Auto. */
  private void configureAutos() {
    // Changed in 2027: addDefault() and add() (were setDefaultOption() and addOption()).
    // Commands v3: a command that uses no mechanism and does nothing (was Commands.none()).
    autoChooser.addDefault(
        "Do nothing", Command.noRequirements(coroutine -> {}).named("Do nothing"));
    autoChooser.add("Drive forward 2 m", drivetrain.driveFor(1.0, 0.0, 0.0, 2.0));

    // Built from pieces, the way v2 does it: Command.sequence(...) runs each leg after the one
    // before ends. 1 m/s for 1.5 s is 1.5 m a side. The robot never turns: swerve can drive
    // sideways and backwards just as easily as forwards.
    autoChooser.add(
        "Drive a square",
        Command.sequence(
                drivetrain.driveFor(1.0, 0.0, 0.0, 1.5),
                drivetrain.driveFor(0.0, 1.0, 0.0, 1.5),
                drivetrain.driveFor(-1.0, 0.0, 0.0, 1.5),
                drivetrain.driveFor(0.0, -1.0, 0.0, 1.5))
            .named("Drive a square"));

    // Written as code, the v3 way. await(...) starts a command and waits here until it finishes,
    // so an ordinary for loop drives the legs of a polygon: each leg turns the direction by
    // 360 / sides degrees. Six sides makes a hexagon.
    autoChooser.add(
        "Drive a hexagon",
        Command.noRequirements(
                coroutine -> {
                  int sides = 6;
                  for (int i = 0; i < sides; i++) {
                    double angle = 2 * Math.PI * i / sides;
                    coroutine.await(
                        drivetrain.driveFor(Math.cos(angle), Math.sin(angle), 0.0, 1.0));
                  }
                })
            .named("Drive a hexagon"));

    // Only swerve can do this: drive in a straight line while spinning. Math.PI rad/s is half a
    // turn per second. Because driveFor is field-relative, the path stays straight even though
    // the robot's front keeps changing.
    autoChooser.add("Spin while driving", drivetrain.driveFor(1.0, 0.0, Math.PI, 3.0));
    // TRY IT: add a "Drive a triangle" auto: copy the hexagon and change sides to 3.
    // Publishing the chooser is what makes it appear in the Driver Station's Auto tab.
    // Changed in 2027: Tunables.publish("Auto choices", ...) (was
    // SmartDashboard.putData("Auto Choices", ...)).
    Tunables.publish("Auto choices", autoChooser);

    // Commands v3: the auto starts from a trigger, like a button. While the robot is enabled in
    // Auto, run whichever routine is picked; leaving Auto cancels it. (v2 did this by hand in
    // Robot.autonomousStart() and teleopStart().)
    //
    // First reset odometry to the starting pose, so every run begins from the same place and
    // field-relative "forward" points down the field. A command can run again once it has
    // finished, so v2's asProxy() isn't needed.
    RobotModeTriggers.autonomous()
        .whileTrue(
            Command.noRequirements(
                    coroutine -> {
                      drivetrain.resetPose(kStartingPose);
                      coroutine.await(autoChooser.getSelected());
                    })
                .named("Selected auto"));
  }
}
