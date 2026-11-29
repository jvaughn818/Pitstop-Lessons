// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTrackWidthMeters;
import static first.robot.Constants.Drive.kWheelBaseMeters;
import static first.robot.Constants.Path.kHeadingP;
import static first.robot.Constants.Path.kTranslationP;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
// Changed in 2027: errors go to the console with DriverStationErrors.reportError() (was
// DriverStation.reportError()).
import org.wpilib.driverstation.DriverStationErrors;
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
 * <p>The constructor also tells PathPlanner how to drive this robot (see {@link
 * #configurePathPlanner()}), so autos drawn in the PathPlanner tab can steer it. That method is
 * the one new part of this file; the rest is the same drivetrain as the earlier swerve lessons.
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

  // Where each module sits relative to the center of the robot (+x forward, +y left). The same
  // positions are in PathPlanner's Settings (flModuleX, ...), so its plans match this robot.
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

  // Odometry: dead reckoning from the wheels and the gyro. PathPlanner's follower trusts it
  // completely, so a wrong pose means the robot follows the path from the wrong place.
  private final SwerveDriveOdometry odometry;

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
    // Must happen before RobotContainer builds the autos: AutoBuilder can only turn a .auto file
    // into a command once it knows how to drive the robot.
    configurePathPlanner();
  }

  private void configurePathPlanner() {
    // The robot's mass, size, wheels and motors, from the PathPlanner tab's Settings (saved in
    // src/main/deploy/pathplanner/settings.json). PathPlanner uses them to plan speeds the robot
    // can actually reach.
    // TRY IT: lower True Max Drive Speed in PathPlanner's Settings from 4.5 to 4.0, restart, and
    // watch every auto slow down. PathPlanner works out how hard the robot can accelerate from it.
    RobotConfig config;
    try {
      config = RobotConfig.fromGUISettings();
    } catch (Exception e) {
      // Without the settings there is nothing to plan with. Report it in the console and leave
      // AutoBuilder unconfigured; RobotContainer checks isConfigured() and falls back to "None".
      DriverStationErrors.reportError(
          "Couldn't read PathPlanner's settings.json, so autos won't run: " + e.getMessage(),
          e.getStackTrace());
      return;
    }
    // The five things AutoBuilder needs, in order: where the robot is, how to reset that, how
    // fast it's going, how to drive it, and how hard to correct when it's off the path. "this::"
    // is a method reference: PathPlanner calls those methods itself, every loop, while a path runs.
    // Changed in 2027: PathPlannerLib's 2027 build passes ChassisVelocities (was ChassisSpeeds),
    // and comes from its SystemCore vendordep (PathplannerLibSystemCoreAlpha.json).
    AutoBuilder.configure(
        this::getPose,
        this::resetPose,
        this::getRobotRelativeVelocities,
        // PathPlanner also sends per-module feedforwards; this simple drivetrain ignores them.
        (velocities, feedforwards) -> driveRobotRelative(velocities),
        // Like FollowPath in lesson 2: drive the path's speed, plus a correction (P) for how far
        // off the robot is, and a separate P for the heading.
        new PPHolonomicDriveController(
            new PIDConstants(kTranslationP, 0.0, 0.0), new PIDConstants(kHeadingP, 0.0, 0.0)),
        config,
        // Real teams return true on the red alliance, so PathPlanner mirrors every path to the
        // other end of the field. This lesson's game only has a blue side, so never mirror.
        // TRY IT: read what this would do on a real field, where the Driver Station reports your
        // alliance color.
        () -> false,
        // The subsystem every path command requires, so joystick driving stops while it runs.
        this);
    // Show the path being followed, and the spot on it the robot is chasing, in AdvantageScope.
    // PathPlanner calls these whenever a path starts and every loop while it runs.
    // Changed in 2027: Telemetry.log() under /Telemetry/Drivetrain/ (was a StructArrayPublisher
    // and a StructPublisher).
    PathPlannerLogging.setLogActivePathCallback(
        poses -> Telemetry.log("Drivetrain/Path", poses.toArray(new Pose2d[0]), Pose2d.struct));
    PathPlannerLogging.setLogTargetPoseCallback(
        pose -> Telemetry.log("Drivetrain/PathTarget", pose, Pose2d.struct));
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
      velocities = velocities.toRobotRelative(getPose().getRotation());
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

  /** Drive at velocities relative to the robot itself (+x is the way it faces). For PathPlanner. */
  // Changed in 2027: takes ChassisVelocities (was driveRobotRelative(ChassisSpeeds)).
  public void driveRobotRelative(ChassisVelocities velocities) {
    // PathPlanner has already turned its field-relative plan into robot-relative velocities, so
    // no rotation here: just discretize, then kinematics.
    setModuleVelocities(
        kinematics.toSwerveModuleVelocities(velocities.discretize(kLoopSeconds)));
  }

  /** How fast the robot is actually moving, relative to itself. PathPlanner reads this. */
  // Changed in 2027: getRobotRelativeVelocities() returns ChassisVelocities (was
  // getRobotRelativeSpeeds() returning ChassisSpeeds).
  public ChassisVelocities getRobotRelativeVelocities() {
    // Forward kinematics: the four measured module velocities back into one robot velocity.
    return kinematics.toChassisVelocities(getModuleVelocities());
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
    resetPose(new Pose2d(getPose().getTranslation(), Rotation2d.ZERO));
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
