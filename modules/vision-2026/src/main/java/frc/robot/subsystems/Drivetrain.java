// Pitstop training lesson: Vision: AprilTags and Pose Estimation (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Drive.kStartingPose;
import static frc.robot.Constants.Drive.kTrackWidthMeters;
import static frc.robot.Constants.Drive.kWheelBaseMeters;
import static frc.robot.Constants.Sim.kCarpetDriftPerMeter;
import static frc.robot.Constants.Sim.kWheelTraction;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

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
  private Rotation2d gyroAngle = Rotation2d.kZero;

  // The pose estimator: odometry plus vision. This is the robot's best guess of where it is.
  private final SwerveDrivePoseEstimator poseEstimator;

  // Plain wheel odometry, kept only so AdvantageScope can show how far it drifts without vision.
  private final SwerveDriveOdometry odometry;

  // Simulation only: where the robot really is. Robot code can't know this on a real field.
  private Pose2d truePose = kStartingPose;

  // Telemetry for AdvantageScope. Structs keep the values typed, so AdvantageScope can draw the
  // robot on the field and the module arrows in its Swerve tab.
  // Pose is the robot on the Field tab, TruePose the cyan ghost, OdometryPose the orange one.
  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Drivetrain");
  private final StructPublisher<Pose2d> posePublisher =
      table.getStructTopic("Pose", Pose2d.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> measuredStatesPublisher =
      table.getStructArrayTopic("MeasuredStates", SwerveModuleState.struct).publish();
  private final StructArrayPublisher<SwerveModuleState> desiredStatesPublisher =
      table.getStructArrayTopic("DesiredStates", SwerveModuleState.struct).publish();
  private final StructPublisher<ChassisSpeeds> speedsPublisher =
      table.getStructTopic("ChassisSpeeds", ChassisSpeeds.struct).publish();
  private final StructPublisher<Rotation2d> headingPublisher =
      table.getStructTopic("Heading", Rotation2d.struct).publish();
  private final StructPublisher<Pose2d> odometryPosePublisher =
      table.getStructTopic("OdometryPose", Pose2d.struct).publish();
  private final StructPublisher<Pose2d> truePosePublisher =
      table.getStructTopic("TruePose", Pose2d.struct).publish();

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
   * @param xMetersPerSecond forward speed
   * @param yMetersPerSecond speed to the left
   * @param omegaRadiansPerSecond spin speed, counterclockwise positive
   * @param fieldRelative if true, "forward" means away from your driver station wall, no matter
   *     which way the robot faces
   */
  public void drive(
      double xMetersPerSecond,
      double yMetersPerSecond,
      double omegaRadiansPerSecond,
      boolean fieldRelative) {
    // Field-relative driving needs to know which way the robot faces. It uses the estimated
    // heading, so resetHeading() (the A button) changes what "forward" means.
    ChassisSpeeds speeds =
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(
                xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond, getPose().getRotation())
            : new ChassisSpeeds(xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond);
    // Corrects the small drift you get from driving and spinning at the same time.
    speeds = ChassisSpeeds.discretize(speeds, TimedRobot.kDefaultPeriod);
    if (Math.abs(speeds.vxMetersPerSecond) < 1e-3
        && Math.abs(speeds.vyMetersPerSecond) < 1e-3
        && Math.abs(speeds.omegaRadiansPerSecond) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Kinematics turns one whole-robot motion into a speed and direction for each wheel.
    setModuleStates(kinematics.toSwerveModuleStates(speeds));
  }

  /** Send each module its own speed and direction. */
  public void setModuleStates(SwerveModuleState[] states) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    SwerveDriveKinematics.desaturateWheelSpeeds(states, kMaxSpeedMetersPerSecond);
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredState(states[i]);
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
      DoubleSupplier xMetersPerSecond,
      DoubleSupplier yMetersPerSecond,
      DoubleSupplier omegaRadiansPerSecond,
      BooleanSupplier fieldRelative) {
    // run() makes a command that requires this subsystem and calls the lambda every loop. It
    // never finishes on its own; an auto or another command using the drivetrain interrupts it.
    return run(() ->
            drive(
                xMetersPerSecond.getAsDouble(),
                yMetersPerSecond.getAsDouble(),
                omegaRadiansPerSecond.getAsDouble(),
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
    resetPose(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
  }

  // How far each wheel has rolled and which way it points: what odometry adds up.
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  private SwerveModuleState[] getDesiredModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getDesiredState();
    }
    return states;
  }

  /** Runs every loop: update the pose estimate and publish telemetry. */
  @Override
  public void periodic() {
    // Both add up how far the wheels rolled since last loop, turned by the gyro's heading. Only
    // the estimator also gets vision measurements, so only it gets pulled back toward the truth.
    poseEstimator.update(gyroAngle, getModulePositions());
    odometry.update(gyroAngle, getModulePositions());

    posePublisher.set(getPose());
    odometryPosePublisher.set(odometry.getPoseMeters());
    truePosePublisher.set(truePose);
    measuredStatesPublisher.set(getModuleStates());
    desiredStatesPublisher.set(getDesiredModuleStates());
    speedsPublisher.set(kinematics.toChassisSpeeds(getModuleStates()));
    headingPublisher.set(getPose().getRotation());
  }

  /** Runs every loop in simulation only: move the simulated motors and gyro. */
  @Override
  public void simulationPeriodic() {
    for (SwerveModule module : modules) {
      module.simulate(TimedRobot.kDefaultPeriod);
    }
    // Move the real robot. Its wheels slip a little, so it travels slightly less than they turn.
    // A Twist2d is "drive this far forward and left while turning this much", in the robot's own
    // frame; exp() applies it to the pose as a smooth arc. dt is one loop, 0.02 s.
    ChassisSpeeds speeds = kinematics.toChassisSpeeds(getModuleStates());
    double dt = TimedRobot.kDefaultPeriod;
    truePose =
        truePose.exp(
            new Twist2d(
                speeds.vxMetersPerSecond * dt * kWheelTraction,
                speeds.vyMetersPerSecond * dt * kWheelTraction,
                speeds.omegaRadiansPerSecond * dt));
    // And the carpet's grain nudges it toward the red wall, wherever it's going.
    double traveled =
        Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond) * dt * kWheelTraction;
    truePose =
        new Pose2d(
            truePose.getTranslation().plus(new Translation2d(kCarpetDriftPerMeter * traveled, 0.0)),
            truePose.getRotation());
    // The gyro measures how the robot really turned.
    // That is why only the position drifts: the heading the estimator gets is always right.
    gyroAngle = truePose.getRotation();
  }
}
