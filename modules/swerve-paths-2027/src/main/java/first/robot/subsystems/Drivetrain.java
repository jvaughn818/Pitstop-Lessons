// Pitstop training lesson: Swerve Paths (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: package first.robot.subsystems (was frc.robot.subsystems).
package first.robot.subsystems;

import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTrackWidthMeters;
import static first.robot.Constants.Drive.kWheelBaseMeters;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command), and TimedRobot is in org.wpilib.framework.
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: the math classes are in org.wpilib.math (was edu.wpi.first.math).
// ChassisVelocities and SwerveModuleVelocity replace ChassisSpeeds and SwerveModuleState.
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// Changed in 2027: Telemetry.log (was a NetworkTables publisher per value).
import org.wpilib.telemetry.Telemetry;

/**
 * A four-module swerve drivetrain: the robot's one subsystem, created by {@code RobotContainer}.
 * It is the same drivetrain as the Swerve Drive lesson, plus three things paths need: {@link
 * #getKinematics()}, {@link #showPath} and {@link #showPathTarget}.
 *
 * <p>Swerve can drive in any direction while spinning. {@link SwerveDriveKinematics} turns "drive
 * this way at this speed" into a speed and direction for each module, and {@link
 * SwerveDriveOdometry} turns the wheels' motion back into where the robot is on the field.
 *
 * <p>Path following depends on odometry: {@code FollowPath} compares {@link #getPose()} with
 * where the path says the robot should be, so a wrong pose means a wrong correction.
 */
public class Drivetrain extends SubsystemBase {
  // One loop: 0.02 s.
  // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was TimedRobot.kDefaultPeriod).
  private static final double kLoopSeconds = TimedRobot.DEFAULT_PERIOD;

  // Module order matters: kinematics, odometry and AdvantageScope all use front-left,
  // front-right, back-left, back-right.
  private final SwerveModule[] modules = {
    new SwerveModule(), new SwerveModule(), new SwerveModule(), new SwerveModule()
  };

  // Where each module sits relative to the center of the robot (+x forward, +y left). From these
  // four positions, kinematics works out how spinning moves each corner.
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

  // Odometry: dead reckoning from the wheels and the gyro. It is only as good as those readings,
  // so on a real robot it slowly drifts.
  private final SwerveDriveOdometry odometry;

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
  }

  /**
   * Drive the robot. Both the joysticks and {@code FollowPath} end up here.
   *
   * @param vx forward speed, meters per second
   * @param vy speed to the left, meters per second
   * @param omega spin speed, radians per second, counterclockwise positive
   * @param fieldRelative if true, "forward" means away from your driver station wall, no matter
   *     which way the robot faces
   */
  public void drive(double vx, double vy, double omega, boolean fieldRelative) {
    // Changed in 2027: new ChassisVelocities(...).toRobotRelative(heading) (was
    // ChassisSpeeds.fromFieldRelativeSpeeds(..., heading)).
    // Field-relative: x and y are along the field. Kinematics needs them along the robot, so
    // toRobotRelative rotates them back by the robot's heading. This is why a path, written in
    // field coordinates, works whichever way the robot faces.
    ChassisVelocities velocities = new ChassisVelocities(vx, vy, omega);
    if (fieldRelative) {
      // Changed in 2027: forward is away from your own wall, which is the field's -x on blue.
      // Subtracting driverForward() turns the driver's directions into the robot's in one step.
      velocities = velocities.toRobotRelative(getPose().getRotation().minus(driverForward()));
    }
    // Corrects the small drift you get from driving and spinning at the same time.
    // Changed in 2027: velocities.discretize(dt) and .vx / .vy / .omega (were
    // ChassisSpeeds.discretize(speeds, dt) and .vxMetersPerSecond / ... / .omegaRadiansPerSecond).
    velocities = velocities.discretize(kLoopSeconds);
    if (Math.abs(velocities.vx) < 1e-3
        && Math.abs(velocities.vy) < 1e-3
        && Math.abs(velocities.omega) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Inverse kinematics: one robot velocity in, four module velocities (speed + angle) out.
    // Changed in 2027: toSwerveModuleVelocities (was toSwerveModuleStates).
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
  // Changed in 2027: setModuleVelocities(SwerveModuleVelocity[]) (was
  // setModuleStates(SwerveModuleState[])).
  public void setModuleVelocities(SwerveModuleVelocity[] velocities) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    // Scaling them together keeps the robot moving in the direction asked, only slower. On a
    // path that shows up as the robot falling behind the ghost.
    // Changed in 2027: desaturateWheelVelocities returns the new array (was
    // desaturateWheelSpeeds, which changed the array in place).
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
   * {@code run(...)} makes a command that requires this subsystem and repeats every 20 ms; it never
   * ends on its own, which is what a default command wants.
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
    // Changed in 2027: Telemetry.log (was a StructArrayPublisher on the Drivetrain table).
    Telemetry.log("Drivetrain/Path", poses, Pose2d.struct);
  }

  /** Show where the robot should be on the path right now (a "ghost" robot in AdvantageScope). */
  public void showPathTarget(Pose2d target) {
    Telemetry.log("Drivetrain/PathTarget", target, Pose2d.struct);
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

  // Changed in 2027: getModuleVelocities (was getModuleStates).
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[modules.length];
    for (int i = 0; i < modules.length; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  // Changed in 2027: getDesiredModuleVelocities (was getDesiredModuleStates).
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
    // Odometry: how far each wheel rolled since last loop, turned by the gyro heading into field
    // directions, added to the pose.
    odometry.update(gyroAngle, getModulePositions());

    // Structs keep the values typed, so AdvantageScope can draw the robot on the field and the
    // module arrows in its Swerve tab.
    // Changed in 2027: Telemetry.log("Drivetrain/...", value, struct), under /Telemetry/ (was a
    // StructPublisher per value on the Drivetrain table).
    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log(
        "Drivetrain/MeasuredVelocities", getModuleVelocities(), SwerveModuleVelocity.struct);
    Telemetry.log(
        "Drivetrain/DesiredVelocities", getDesiredModuleVelocities(), SwerveModuleVelocity.struct);
    // Forward kinematics: the four measured module velocities back into one robot velocity.
    // Changed in 2027: toChassisVelocities (was toChassisSpeeds).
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

  // Packs each module as two numbers, angle (radians) then speed (m/s), one module after another.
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
    // Angle = rate x time, added up every loop.
    double omega = kinematics.toChassisVelocities(getModuleVelocities()).omega;
    gyroAngle = gyroAngle.plus(Rotation2d.fromRadians(omega * kLoopSeconds));
  }
}
