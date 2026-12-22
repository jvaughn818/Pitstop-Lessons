// Pitstop training lesson: Full Robot (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTrackWidthMeters;
import static first.robot.Constants.Drive.kWheelBaseMeters;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
// Changed in 2027: ChassisVelocities and SwerveModuleVelocity (were ChassisSpeeds and
// SwerveModuleState), all under org.wpilib.math (was edu.wpi.first.math).
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// Changed in 2027: Telemetry.log() replaces the NetworkTables publishers 2026 set up by hand.
import org.wpilib.telemetry.Telemetry;

/**
 * A four-module swerve drivetrain.
 *
 * <p>Swerve can drive in any direction while spinning. {@link SwerveDriveKinematics} turns "drive
 * this way at this speed" into a speed and direction for each module, and {@link
 * SwerveDriveOdometry} turns the wheels' motion back into where the robot is on the field.
 *
 * <p>The same drivetrain as lessons 1 and 2. It drives with the sticks as its default command (set
 * in {@link first.robot.RobotContainer}), and the autos take it over with {@link
 * first.robot.commands.FollowPath}. It knows nothing about the elevator, arm or intake, which is why
 * it can drive while they move.
 */
public class Drivetrain extends SubsystemBase {
  // One loop, 20 ms, in seconds.
  // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was kDefaultPeriod).
  private static final double kLoopSeconds = TimedRobot.DEFAULT_PERIOD;

  // Module order matters: kinematics, odometry and AdvantageScope all use front-left,
  // front-right, back-left, back-right.
  private final SwerveModule[] modules = {
    new SwerveModule(), new SwerveModule(), new SwerveModule(), new SwerveModule()
  };

  // Where each module sits relative to the center of the robot (+x forward, +y left).
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(
          new Translation2d(kWheelBaseMeters / 2, kTrackWidthMeters / 2),
          new Translation2d(kWheelBaseMeters / 2, -kTrackWidthMeters / 2),
          new Translation2d(-kWheelBaseMeters / 2, kTrackWidthMeters / 2),
          new Translation2d(-kWheelBaseMeters / 2, -kTrackWidthMeters / 2));

  // A real robot reads its heading from a gyro. In simulation we work it out from how the
  // wheels are moving (see simulationPeriodic).
  // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
  private Rotation2d gyroAngle = Rotation2d.ZERO;

  private final SwerveDriveOdometry odometry;

  public Drivetrain() {
    // Start odometry at kStartingPose; each auto resets it there again.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
  }

  /**
   * Drive the robot.
   *
   * <p>Changed in 2027: the parameters are named vx, vy and omega with the units written here (were
   * xMetersPerSecond, yMetersPerSecond and omegaRadiansPerSecond).
   *
   * @param vx forward speed, meters per second
   * @param vy speed to the left, meters per second
   * @param omega spin speed, radians per second, counterclockwise positive
   * @param fieldRelative if true, "forward" means away from your driver station wall, no matter
   *     which way the robot faces
   */
  public void drive(double vx, double vy, double omega, boolean fieldRelative) {
    // Changed in 2027: new ChassisVelocities(...).toRobotRelative(heading) (was
    // ChassisSpeeds.fromFieldRelativeSpeeds(...)). Field-relative input is turned into the
    // robot's own forward/left, because that is what the modules need.
    ChassisVelocities velocities = new ChassisVelocities(vx, vy, omega);
    if (fieldRelative) {
      // Changed in 2027: forward is away from your own wall, which is the field's -x on blue.
      // Subtracting driverForward() turns the driver's directions into the robot's in one step.
      velocities = velocities.toRobotRelative(getPose().getRotation().minus(driverForward()));
    }
    // Corrects the small drift you get from driving and spinning at the same time.
    // Changed in 2027: velocities.discretize() and the fields vx, vy, omega (were
    // ChassisSpeeds.discretize() and vxMetersPerSecond, vyMetersPerSecond, omegaRadiansPerSecond).
    velocities = velocities.discretize(kLoopSeconds);
    // Below 1 mm/s (or 1 mrad/s) counts as "not moving".
    if (Math.abs(velocities.vx) < 1e-3
        && Math.abs(velocities.vy) < 1e-3
        && Math.abs(velocities.omega) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Changed in 2027: toSwerveModuleVelocities() (was toSwerveModuleStates()).
    setModuleVelocities(kinematics.toSwerveModuleVelocities(velocities));
  }

  /**
   * Drive with x and y along the field itself (+x toward the blue wall), as a path gives them,
   * whichever alliance you're on.
   */
  public void driveAlongField(double vx, double vy, double omega) {
    // drive() turns the driver's directions by driverForward(). Turn the field's the other way
    // first, so the two cancel out.
    Translation2d driver = new Translation2d(vx, vy).rotateBy(driverForward().unaryMinus());
    drive(driver.getX(), driver.getY(), omega, true);
  }

  /** Send each module its own speed and direction. */
  public void setModuleVelocities(SwerveModuleVelocity[] velocities) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    // Changed in 2027: desaturateWheelVelocities() returns the new array (was
    // desaturateWheelSpeeds(), which changed the array in place).
    velocities =
        SwerveDriveKinematics.desaturateWheelVelocities(velocities, kMaxSpeedMetersPerSecond);
    for (int i = 0; i < modules.length; i++) {
      // Changed in 2027: setDesiredVelocity() (was setDesiredState()).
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
   * <p>The inputs are suppliers (functions), so they are read fresh every loop. {@code run} repeats
   * its lambda every 20 ms and never finishes on its own; another command that needs the
   * drivetrain, like a path, interrupts it.
   */
  public Command driveCommand(
      DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier omega, BooleanSupplier fieldRelative) {
    return run(() ->
            drive(
                vx.getAsDouble(),
                vy.getAsDouble(),
                omega.getAsDouble(),
                fieldRelative.getAsBoolean()))
        .withName("Drive");
  }

  /** The drivetrain's kinematics, which path generation needs to respect each module's limits. */
  public SwerveDriveKinematics getKinematics() {
    return kinematics;
  }

  /** Show a path on the field in AdvantageScope. */
  public void showPath(Pose2d[] poses) {
    // Changed in 2027: Telemetry.log() under /Telemetry/Drivetrain/ (was a StructArrayPublisher).
    Telemetry.log("Drivetrain/Path", poses, Pose2d.struct);
  }

  /** Show where the robot should be on the path right now (a "ghost" robot in AdvantageScope). */
  public void showPathTarget(Pose2d target) {
    Telemetry.log("Drivetrain/PathTarget", target, Pose2d.struct);
  }

  /** Where odometry thinks the robot is on the field. */
  public Pose2d getPose() {
    // Changed in 2027: getPose() (was getPoseMeters()). Still meters.
    return odometry.getPose();
  }

  /** Move the robot's idea of where it is, for example at the start of an autonomous routine. */
  public void resetPose(Pose2d pose) {
    odometry.resetPosition(gyroAngle, getModulePositions(), pose);
  }

  /** Make the direction the robot faces now "forward" for field-relative driving. */
  public void resetHeading() {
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

  // Changed in 2027: getModuleVelocities() and getDesiredModuleVelocities() (were
  // getModuleStates() and getDesiredModuleStates()), as the type is now SwerveModuleVelocity.
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  private SwerveModuleVelocity[] getDesiredModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getDesiredVelocity();
    }
    return velocities;
  }

  /** Runs every loop: update odometry and log telemetry for AdvantageScope. */
  @Override
  public void periodic() {
    // Add up how far each wheel rolled since the last loop, and in which direction.
    odometry.update(gyroAngle, getModulePositions());

    // Structs keep the values typed, so AdvantageScope can draw the robot on the field and the
    // module arrows in its Swerve tab.
    // Changed in 2027: topics MeasuredVelocities, DesiredVelocities and ChassisVelocities (were
    // MeasuredStates, DesiredStates and ChassisSpeeds), all under /Telemetry/Drivetrain/.
    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log(
        "Drivetrain/MeasuredVelocities", getModuleVelocities(), SwerveModuleVelocity.struct);
    Telemetry.log(
        "Drivetrain/DesiredVelocities", getDesiredModuleVelocities(), SwerveModuleVelocity.struct);
    Telemetry.log(
        "Drivetrain/ChassisVelocities",
        kinematics.toChassisVelocities(getModuleVelocities()),
        ChassisVelocities.struct);
    Telemetry.log("Drivetrain/Heading", getPose().getRotation(), Rotation2d.struct);

    // AdvantageScope 2026's Swerve tab does not know the 2027 SwerveModuleVelocity type yet, so
    // also log the modules as [angle, speed, angle, speed, ...] arrays, which it does read.
    Telemetry.log("Drivetrain/MeasuredStates", toAngleSpeedArray(getModuleVelocities()));
    Telemetry.log("Drivetrain/DesiredStates", toAngleSpeedArray(getDesiredModuleVelocities()));
  }

  // Packs each module as two numbers: its angle in radians, then its speed in m/s.
  private static double[] toAngleSpeedArray(SwerveModuleVelocity[] velocities) {
    double[] values = new double[velocities.length * 2];
    for (int i = 0; i < velocities.length; i++) {
      values[i * 2] = velocities[i].angle.getRadians();
      values[i * 2 + 1] = velocities[i].velocity;
    }
    return values;
  }

  /** Runs every loop in simulation only: move the simulated motors and gyro. */
  @Override
  public void simulationPeriodic() {
    for (SwerveModule module : modules) {
      module.simulate(kLoopSeconds);
    }
    // Work out how fast the robot is actually spinning from the wheels, and turn the gyro.
    // (Turn rate in rad/s) x (seconds per loop) = how far it turned this loop.
    // Changed in 2027: toChassisVelocities(...).omega (was toChassisSpeeds(...)
    // .omegaRadiansPerSecond).
    double omega = kinematics.toChassisVelocities(getModuleVelocities()).omega;
    gyroAngle = gyroAngle.plus(Rotation2d.fromRadians(omega * kLoopSeconds));
  }
}
