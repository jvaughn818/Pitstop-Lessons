// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTrackWidthMeters;
import static first.robot.Constants.Drive.kWheelBaseMeters;
import static first.robot.Constants.Sim.kCarpetDriftPerMeter;
import static first.robot.Constants.Sim.kWheelTraction;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command), and TimedRobot is in org.wpilib.framework.
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: math classes are in org.wpilib.math.* (was edu.wpi.first.math.*).
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
// Changed in 2027: ChassisVelocities and SwerveModuleVelocity (were ChassisSpeeds and
// SwerveModuleState).
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// Changed in 2027: Matrix is in org.wpilib.math.linalg (was edu.wpi.first.math).
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
// Changed in 2027: Telemetry replaces the NetworkTables struct publishers.
import org.wpilib.telemetry.Telemetry;

/**
 * A four-module swerve drivetrain that knows where it is from its wheels, its gyro, and a camera.
 *
 * <p>Wheel odometry alone drifts: wheels slip, so the robot isn't quite where they say. A {@link
 * SwerveDrivePoseEstimator} does the same odometry, and also takes position measurements from
 * vision ({@link #addVisionMeasurement}) and blends them in, trusting each one as much as it
 * deserves.
 *
 * <p>This is the same drivetrain as the Swerve Drive lesson. What is new here: the pose estimator
 * in place of plain odometry, {@link #addVisionMeasurement}, and a simulated "true" pose that
 * drifts away from what the wheels report, so there is something for vision to fix.
 */
public class Drivetrain extends SubsystemBase {
  // One robot loop, 0.02 s.
  // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was TimedRobot.kDefaultPeriod).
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

  // A real robot reads its heading from a gyro, which measures how the robot really turns. In
  // simulation it follows the simulated robot (see simulationPeriodic).
  // Changed in 2027: Rotation2d.ZERO (was Rotation2d.kZero).
  private Rotation2d gyroAngle = Rotation2d.ZERO;

  // The pose estimator: odometry plus vision. This is the robot's best guess of where it is.
  private final SwerveDrivePoseEstimator poseEstimator;

  // Plain wheel odometry, kept only so AdvantageScope can show how far it drifts without vision.
  private final SwerveDriveOdometry odometry;

  // Simulation only: where the robot really is. Robot code can't know this on a real field.
  private Pose2d truePose = kStartingPose;

  // Changed in 2027: no publisher fields. periodic() calls Telemetry.log() instead (was a
  // NetworkTable "Drivetrain" with one StructPublisher per value).

  public Drivetrain() {
    // Both start from the same gyro angle, wheel positions and starting pose. From then on they
    // only differ by the vision measurements the estimator gets. This constructor uses WPILib's
    // default trust in odometry; each vision measurement brings its own (see Vision.trust()).
    poseEstimator =
        new SwerveDrivePoseEstimator(kinematics, gyroAngle, getModulePositions(), kStartingPose);
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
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
  // Changed in 2027: parameters vx, vy, omega (were xMetersPerSecond, yMetersPerSecond,
  // omegaRadiansPerSecond), matching ChassisVelocities' field names.
  public void drive(double vx, double vy, double omega, boolean fieldRelative) {
    // Field-relative driving needs to know which way the robot faces. It uses the estimated
    // heading, so resetHeading() (the A button) changes what "forward" means.
    // Changed in 2027: new ChassisVelocities(...).toRobotRelative(heading) (was
    // ChassisSpeeds.fromFieldRelativeSpeeds(..., heading)).
    ChassisVelocities velocities = new ChassisVelocities(vx, vy, omega);
    if (fieldRelative) {
      // Changed in 2027: forward is away from your own wall, which is the field's -x on blue.
      // Subtracting driverForward() turns the driver's directions into the robot's in one step.
      velocities = velocities.toRobotRelative(getPose().getRotation().minus(driverForward()));
    }
    // Corrects the small drift you get from driving and spinning at the same time.
    // Changed in 2027: velocities.discretize(dt), an instance method (was the static
    // ChassisSpeeds.discretize(speeds, dt)); fields vx, vy, omega (were vxMetersPerSecond,
    // vyMetersPerSecond, omegaRadiansPerSecond).
    velocities = velocities.discretize(kLoopSeconds);
    if (Math.abs(velocities.vx) < 1e-3
        && Math.abs(velocities.vy) < 1e-3
        && Math.abs(velocities.omega) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Kinematics turns one whole-robot motion into a speed and direction for each wheel.
    // Changed in 2027: toSwerveModuleVelocities() (was toSwerveModuleStates()).
    setModuleVelocities(kinematics.toSwerveModuleVelocities(velocities));
  }

  /** Send each module its own speed and direction. */
  // Changed in 2027: setModuleVelocities(SwerveModuleVelocity[]) (was
  // setModuleStates(SwerveModuleState[])).
  public void setModuleVelocities(SwerveModuleVelocity[] velocities) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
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

  /** A command that drives with the given (usually joystick) inputs until it is interrupted. */
  public Command driveCommand(
      DoubleSupplier vx, DoubleSupplier vy, DoubleSupplier omega, BooleanSupplier fieldRelative) {
    // run() makes a command that requires this subsystem and calls the lambda every loop. It
    // never finishes on its own; an auto or another command using the drivetrain interrupts it.
    return run(() ->
            drive(
                vx.getAsDouble(),
                vy.getAsDouble(),
                omega.getAsDouble(),
                fieldRelative.getAsBoolean()))
        .withName("Drive");
  }

  /** Where the robot thinks it is on the field: odometry corrected by vision. */
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /**
   * Blend in a position measured by vision.
   *
   * @param pose where the camera says the robot was
   * @param timestampSeconds when the picture was taken (not when the result arrived)
   * @param stdDevs how far off the measurement might be in x, y (meters) and heading (radians):
   *     bigger means trust it less
   */
  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    // The estimator keeps a short history of its odometry. It looks up where odometry said the
    // robot was at timestampSeconds, moves that old estimate part of the way toward the camera's
    // pose, then replays the wheel movement since. How far it moves depends on how its trust in
    // odometry compares with stdDevs: a small stdDevs pulls hard, a big one barely nudges.
    poseEstimator.addVisionMeasurement(pose, timestampSeconds, stdDevs);
  }

  /** Tell the robot where it is, for example at the start of an autonomous routine. */
  public void resetPose(Pose2d pose) {
    // Only the robot's belief changes; the robot (and truePose in simulation) stays put.
    poseEstimator.resetPosition(gyroAngle, getModulePositions(), pose);
    odometry.resetPosition(gyroAngle, getModulePositions(), pose);
  }

  /** Simulation only: where the robot really is. Only the simulated camera may use this. */
  public Pose2d getSimulatedTruePose() {
    return truePose;
  }

  /** Simulation only: pick the robot up and put it down at {@code pose}, facing that way. */
  public void simulatePlacingRobot(Pose2d pose) {
    truePose = pose;
    gyroAngle = pose.getRotation();
    resetPose(pose);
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

  // How far each wheel has rolled and which way it points: what odometry adds up.
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  // Changed in 2027: getModuleVelocities() and getDesiredModuleVelocities() return
  // SwerveModuleVelocity[] (were getModuleStates() and getDesiredModuleStates() with
  // SwerveModuleState[]).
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

  /** Runs every loop: update the pose estimate and log telemetry for AdvantageScope. */
  @Override
  public void periodic() {
    // Both add up how far the wheels rolled since last loop, turned by the gyro's heading. Only
    // the estimator also gets vision measurements, so only it gets pulled back toward the truth.
    poseEstimator.update(gyroAngle, getModulePositions());
    odometry.update(gyroAngle, getModulePositions());

    // Structs keep the values typed, so AdvantageScope can draw the robot on the field and the
    // module arrows in its Swerve tab.
    // Pose is the robot on the Field tab, TruePose the cyan ghost, OdometryPose the orange one.
    // Changed in 2027: Telemetry.log("Drivetrain/...", value, Type.struct), under /Telemetry/ (was
    // publisher.set(value)); odometry.getPose() (was odometry.getPoseMeters()).
    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log("Drivetrain/OdometryPose", odometry.getPose(), Pose2d.struct);
    Telemetry.log("Drivetrain/TruePose", truePose, Pose2d.struct);
    Telemetry.log(
        "Drivetrain/MeasuredVelocities", getModuleVelocities(), SwerveModuleVelocity.struct);
    Telemetry.log(
        "Drivetrain/DesiredVelocities", getDesiredModuleVelocities(), SwerveModuleVelocity.struct);
    // Changed in 2027: kinematics.toChassisVelocities() (was toChassisSpeeds()).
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

  // Changed in 2027: new helper for the AdvantageScope workaround above (2026 published
  // SwerveModuleState structs, which AdvantageScope reads directly).
  private static double[] toAngleSpeedArray(SwerveModuleVelocity[] velocities) {
    double[] values = new double[velocities.length * 2];
    for (int i = 0; i < velocities.length; i++) {
      // Changed in 2027: the .velocity field (was .speedMetersPerSecond).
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
    // Move the real robot. Its wheels slip a little, so it travels slightly less than they turn.
    // A Twist2d is "drive this far forward and left while turning this much", in the robot's own
    // frame; exp() turns it into the smooth arc that does that, and plus() applies the arc.
    ChassisVelocities velocities = kinematics.toChassisVelocities(getModuleVelocities());
    double dt = kLoopSeconds;
    // Changed in 2027: truePose.plus(twist.exp()) (was truePose.exp(twist)).
    truePose =
        truePose.plus(
            new Twist2d(
                    velocities.vx * dt * kWheelTraction,
                    velocities.vy * dt * kWheelTraction,
                    velocities.omega * dt)
                .exp());
    // And the carpet's grain nudges it toward the blue wall (+x), wherever it's going.
    double traveled = Math.hypot(velocities.vx, velocities.vy) * dt * kWheelTraction;
    truePose =
        new Pose2d(
            truePose.getTranslation().plus(new Translation2d(kCarpetDriftPerMeter * traveled, 0.0)),
            truePose.getRotation());
    // The gyro measures how the robot really turned.
    // That is why only the position drifts: the heading the estimator gets is always right.
    gyroAngle = truePose.getRotation();
  }
}
