// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.mechanisms;

import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTrackWidthMeters;
import static first.robot.Constants.Drive.kWheelBaseMeters;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
// Commands v3: Command, Mechanism and Scheduler come from org.wpilib.command3
// (vendordeps/CommandsV3.json). Commands v2 used Command and SubsystemBase from org.wpilib.command2.
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
// Changed in 2027: RobotBase and TimedRobot are in org.wpilib.framework (were in
// edu.wpi.first.wpilibj).
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: geometry and kinematics are in org.wpilib.math (was edu.wpi.first.math).
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
// Changed in 2027: ChassisVelocities and SwerveModuleVelocity (were ChassisSpeeds and
// SwerveModuleState).
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Timer;
// Changed in 2027: Telemetry.log() (was NetworkTables publishers from
// edu.wpi.first.networktables).
import org.wpilib.telemetry.Telemetry;

/**
 * A four-module swerve drivetrain: the robot's one mechanism, created by {@code RobotContainer}.
 *
 * <p>Swerve can drive in any direction while spinning. {@link SwerveDriveKinematics} turns "drive
 * this way at this speed" into a speed and direction for each module, and {@link
 * SwerveDriveOdometry} turns the wheels' motion back into where the robot is on the field.
 *
 * <p>The words to know:
 *
 * <ul>
 *   <li>{@link ChassisVelocities}: how the whole robot moves. {@code vx} forward and {@code vy}
 *       left in meters per second, and {@code omega} spin in radians per second (counterclockwise
 *       positive).
 *   <li>{@link SwerveModuleVelocity}: what one module does. A wheel speed in meters per second
 *       and the direction the wheel points. (Many teams and older docs call this a "module
 *       state".)
 *   <li>{@link SwerveModulePosition}: how far one wheel has rolled in total, and its direction.
 *       Odometry adds these up to track the robot.
 *   <li>{@link Pose2d}: where the robot is on the field (x, y in meters) and which way it faces.
 * </ul>
 *
 * <p>In Commands v3 a robot part is a <b>mechanism</b> ({@link Mechanism}, was a subsystem). It
 * has no {@code periodic()}: commands do the driving, and odometry, logging and the simulator run
 * in a periodic callback added with {@link Scheduler#addPeriodic(Runnable)}.
 *
 * <p>Read {@link SwerveModule} after this file to see how one module reaches its velocity. It has
 * no command code, so it is the same as in the Swerve Drive lesson.
 */
public class Drivetrain implements Mechanism {
  // One loop of the robot program: 0.02 s.
  // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was TimedRobot.kDefaultPeriod).
  private static final double kLoopSeconds = TimedRobot.DEFAULT_PERIOD;

  // Module order matters: kinematics, odometry and AdvantageScope all use front-left,
  // front-right, back-left, back-right.
  private final SwerveModule[] modules = {
    new SwerveModule(), new SwerveModule(), new SwerveModule(), new SwerveModule()
  };

  // Where each module sits relative to the center of the robot (+x forward, +y left).
  //
  // This is all kinematics needs. Every wheel gets the robot's drive speed (vx, vy), plus the
  // extra speed from spinning: a wheel at distance r from the center moves omega * r sideways to
  // that line, so spinning pushes each corner in a different direction. Adding the two gives each
  // wheel its own speed and angle.
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          new Translation2d(kWheelBaseMeters / 2, kTrackWidthMeters / 2),
          new Translation2d(kWheelBaseMeters / 2, -kTrackWidthMeters / 2),
          new Translation2d(-kWheelBaseMeters / 2, kTrackWidthMeters / 2),
          new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2));

  // A real robot reads its heading from a gyro. In simulation we work it out from how the
  // wheels are moving (see update).
  // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
  private Rotation2d gyroAngle = Rotation2d.ZERO;

  // Odometry: dead reckoning, like counting your steps with your eyes closed. It is only as good
  // as the wheel and gyro readings, so on a real robot it slowly drifts (wheels slip, robots get
  // bumped). Teams correct it with vision; see the Vision lesson.
  private final SwerveDriveOdometry odometry;

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);

    // Commands v3: mechanisms have no periodic(). A periodic callback runs every loop, in every
    // mode, after the robot checks for disable and before the commands run. It must not drive
    // the robot; that's the commands' job.
    Scheduler.getDefault().addPeriodic(this::update);
  }

  /**
   * Drive the robot.
   *
   * @param vx forward speed, meters per second
   * @param vy speed to the left, meters per second
   * @param omega spin speed, radians per second, counterclockwise positive
   * @param fieldRelative if true, "forward" means away from your driver station wall, no matter
   *     which way the robot faces
   */
  // Changed in 2027: the parameters are vx, vy and omega (were xMetersPerSecond,
  // yMetersPerSecond and omegaRadiansPerSecond), matching ChassisVelocities' fields.
  public void drive(double vx, double vy, double omega, boolean fieldRelative) {
    ChassisVelocities velocities = new ChassisVelocities(vx, vy, omega);
    // Field-relative: the driver's x and y are along the field. Kinematics needs them along the
    // robot, so toRobotRelative rotates them back by the robot's heading. Facing left (90 deg),
    // "drive down the field" becomes "drive to the robot's right".
    // Changed in 2027: velocities.toRobotRelative(heading) (was
    // ChassisSpeeds.fromFieldRelativeSpeeds(x, y, omega, heading)).
    if (fieldRelative) {
      // Changed in 2027: forward is away from your own wall, which is the field's -x on blue.
      // Subtracting driverForward() turns the driver's directions into the robot's in one step.
      velocities = velocities.toRobotRelative(getPose().getRotation().minus(driverForward()));
    }
    // Corrects the small drift you get from driving and spinning at the same time. The robot turns
    // during each 20 ms step, so a straight-line command would curve a little; discretize works
    // out the velocities that land exactly where you asked by the end of the step.
    // Changed in 2027: velocities.discretize(dt), which returns a new object (was the static
    // ChassisSpeeds.discretize(speeds, dt)).
    velocities = velocities.discretize(kLoopSeconds);
    // Changed in 2027: the fields are vx, vy and omega (were vxMetersPerSecond,
    // vyMetersPerSecond and omegaRadiansPerSecond).
    if (Math.abs(velocities.vx) < 1e-3
        && Math.abs(velocities.vy) < 1e-3
        && Math.abs(velocities.omega) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Inverse kinematics: one ChassisVelocities for the robot in, four SwerveModuleVelocities
    // out, in the same front-left, front-right, back-left, back-right order as the modules.
    // Changed in 2027: toSwerveModuleVelocities() (was toSwerveModuleStates()).
    setModuleVelocities(kinematics.toSwerveModuleVelocities(velocities));
  }

  /** Send each module its own speed and direction. */
  // Changed in 2027: setModuleVelocities(SwerveModuleVelocity[]) (was
  // setModuleStates(SwerveModuleState[])).
  public void setModuleVelocities(SwerveModuleVelocity[] velocities) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    // Scaling them together keeps the ratios between wheels, so the robot still moves in the
    // direction you asked, only slower. Clipping one wheel alone would bend the path.
    // Changed in 2027: desaturateWheelVelocities() returns the slowed-down array (was
    // desaturateWheelSpeeds(), which changed the array in place).
    velocities =
        SwerveDriveKinematics.desaturateWheelVelocities(velocities, kMaxSpeedMetersPerSecond);
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredVelocity(velocities[i]);
    }
  }

  /** Stop all four wheels. */
  public void stop() {
    for (SwerveModule module : modules) {
      module.stop();
    }
  }

  /**
   * A command that drives with the given (usually joystick) inputs until it is interrupted.
   *
   * <p>The inputs are suppliers: functions the command calls every loop to get fresh values.
   * {@code runRepeatedly(...)} makes a command that uses this mechanism and repeats every 20 ms;
   * it never ends on its own, which is what a default command wants.
   */
  public Command driveCommand(
      DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier omega, BooleanSupplier fieldRelative) {
    // Commands v3: runRepeatedly(...) is v2's run(...). Every command needs a name, given with
    // .named(...) (v2's withName was optional). The priority is just below the default, so any
    // other command that needs the drivetrain, like an auto, takes over from it.
    return runRepeatedly(
            () ->
                drive(
                    vx.getAsDouble(),
                    vy.getAsDouble(),
                    omega.getAsDouble(),
                    fieldRelative.getAsBoolean()))
        .withPriority(Command.DEFAULT_PRIORITY - 1)
        .named("Drive");
  }

  /**
   * A command that drives field-relative at a fixed speed for some seconds, then stops.
   *
   * <p>Speeds are in meters per second (vx forward, vy left) and radians per second (omega,
   * counterclockwise positive).
   */
  public Command driveFor(double vx, double vy, double omega, double seconds) {
    // Commands v3: the whole command is one block of code. coroutine.yield() pauses it until the
    // next 20 ms loop, so this reads as "drive, wait a loop, again, until the time is up".
    // (v2 built the same thing from run(...).withTimeout(...).andThen(runOnce(...)).)
    //
    // whenExited(this::stop) stops the wheels however the command ends: when the time is up,
    // and also when it's cancelled partway, for example when Auto ends mid-drive. A stop() after
    // the loop would only run in the first case.
    return run(coroutine -> {
          Timer timer = new Timer();
          timer.start();
          while (!timer.hasElapsed(seconds)) {
            drive(vx, vy, omega, true);
            coroutine.yield();
          }
        })
        .whenExited(this::stop)
        .named(String.format("Drive (%.1f, %.1f, %.1f) for %.1f s", vx, vy, omega, seconds));
  }

  /** Where odometry thinks the robot is on the field. */
  public Pose2d getPose() {
    // Changed in 2027: odometry.getPose() (was getPoseMeters()).
    return odometry.getPose();
  }

  /** Move the robot's idea of where it is, for example at the start of an autonomous routine. */
  public void resetPose(Pose2d pose) {
    // The gyro keeps its own angle; odometry remembers the difference between the gyro and the
    // new pose, and applies it from now on.
    odometry.resetPosition(gyroAngle, getModulePositions(), pose);
  }

  /** Make the direction the robot faces now "forward" for field-relative driving. */
  public void resetHeading() {
    // Keep the position, set the heading to driverForward(). Field-relative driving uses the
    // pose's heading, so whatever way the robot faces now becomes "forward".
    resetPose(new Pose2d(getPose().getTranslation(), driverForward()));
  }

  /**
   * The field heading that points away from your driver station wall: "forward" for the driver.
   * The robot starts on the blue side facing this way.
   */
  // Changed in 2027: the field's origin is its center and +x points toward the blue wall (in 2026
  // the origin was the blue corner and +x pointed toward red), so a blue driver's forward is the
  // field's -x. MatchState.getAlliance() and Alliance.RED (were DriverStation.getAlliance() and
  // DriverStation.Alliance.Red). Pitstop's Driver Station sets the alliance; with none, use blue.
  public static Rotation2d driverForward() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED
        ? Rotation2d.ZERO
        : Rotation2d.k180deg;
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  // Changed in 2027: getModuleVelocities() (was getModuleStates()).
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  // Changed in 2027: getDesiredModuleVelocities() (was getDesiredModuleStates()).
  private SwerveModuleVelocity[] getDesiredModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getDesiredVelocity();
    }
    return velocities;
  }

  /**
   * The periodic callback: runs every loop. Stops the wheels when disabled, updates odometry, logs
   * telemetry for AdvantageScope and, in simulation, moves the simulated motors and gyro.
   */
  private void update() {
    // The scheduler has already stopped any command using the drivetrain; also stop the wheels
    // so the robot doesn't keep rolling on the last voltage while disabled.
    // Changed in 2027: RobotState is in org.wpilib.driverstation (was edu.wpi.first.wpilibj).
    if (RobotState.isDisabled()) {
      stop();
    }

    // Odometry: compare each wheel's distance and angle with last loop's to get how far the robot
    // moved (forward kinematics), turn that by the gyro heading into field directions, and add it
    // to the pose. The gyro, not the wheels, decides the heading, because wheels slip when
    // spinning.
    odometry.update(gyroAngle, getModulePositions());

    // Structs keep the values typed, so AdvantageScope can draw the robot on the field and the
    // module arrows in its Swerve tab. Each value appears under /Telemetry/ in NetworkTables.
    // Changed in 2027: Telemetry.log(name, value, struct) every loop (was a StructPublisher field
    // per value and publisher.set(value)).
    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log(
        "Drivetrain/MeasuredVelocities", getModuleVelocities(), SwerveModuleVelocity.struct);
    Telemetry.log(
        "Drivetrain/DesiredVelocities", getDesiredModuleVelocities(), SwerveModuleVelocity.struct);
    // Forward kinematics: the four measured module velocities back into one robot velocity.
    // Changed in 2027: toChassisVelocities() (was toChassisSpeeds()).
    Telemetry.log(
        "Drivetrain/ChassisVelocities",
        kinematics.toChassisVelocities(getModuleVelocities()),
        ChassisVelocities.struct);
    Telemetry.log("Drivetrain/Heading", getPose().getRotation(), Rotation2d.struct);

    // AdvantageScope 2026's Swerve tab does not know the 2027 SwerveModuleVelocity type yet, so
    // also log the modules as [angle, speed, angle, speed, ...] arrays, which it does read.
    // Changed in 2027: these number arrays are new (2026 published SwerveModuleState structs
    // under MeasuredStates and DesiredStates, which AdvantageScope reads directly).
    Telemetry.log("Drivetrain/MeasuredStates", toAngleSpeedArray(getModuleVelocities()));
    Telemetry.log("Drivetrain/DesiredStates", toAngleSpeedArray(getDesiredModuleVelocities()));

    if (RobotBase.isSimulation()) {
      simulate();
    }
  }

  private static double[] toAngleSpeedArray(SwerveModuleVelocity[] velocities) {
    double[] values = new double[velocities.length * 2];
    for (int i = 0; i < velocities.length; i++) {
      // Angle in radians, then speed in meters per second, for each module in order.
      values[i * 2] = velocities[i].angle.getRadians();
      values[i * 2 + 1] = velocities[i].velocity;
    }
    return values;
  }

  /** In simulation only: move the simulated motors and gyro. */
  private void simulate() {
    for (SwerveModule module : modules) {
      module.simulate(kLoopSeconds);
    }
    // Work out how fast the robot is actually spinning from the wheels, and turn the gyro.
    // Angle = rate x time, added up every loop.
    double omega = kinematics.toChassisVelocities(getModuleVelocities()).omega;
    gyroAngle = gyroAngle.plus(Rotation2d.fromRadians(omega * kLoopSeconds));
  }
}
