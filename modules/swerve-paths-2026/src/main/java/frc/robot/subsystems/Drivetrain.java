// Pitstop training lesson: Swerve Paths (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Drive.kStartingPose;
import static frc.robot.Constants.Drive.kTrackWidthMeters;
import static frc.robot.Constants.Drive.kWheelBaseMeters;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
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
  private Rotation2d gyroAngle = Rotation2d.kZero;

  // Odometry: dead reckoning from the wheels and the gyro. It is only as good as those readings,
  // so on a real robot it slowly drifts.
  private final SwerveDriveOdometry odometry;

  // Telemetry for AdvantageScope. Structs keep the values typed, so AdvantageScope can draw the
  // robot on the field and the module arrows in its Swerve tab.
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
  // The path being followed and where the robot should be on it right now. AdvantageScope draws
  // them as a line and a "ghost" robot.
  private final StructArrayPublisher<Pose2d> pathPublisher =
      table.getStructArrayTopic("Path", Pose2d.struct).publish();
  private final StructPublisher<Pose2d> pathTargetPublisher =
      table.getStructTopic("PathTarget", Pose2d.struct).publish();

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
  }

  /**
   * Drive the robot. Both the joysticks and {@code FollowPath} end up here.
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
    // Field-relative: x and y are along the field. Kinematics needs them along the robot, so
    // fromFieldRelativeSpeeds rotates them back by the robot's heading. This is why a path,
    // written in field coordinates, works whichever way the robot faces.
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
    // Inverse kinematics: one robot speed in, four module states (speed + angle) out.
    setModuleStates(kinematics.toSwerveModuleStates(speeds));
  }

  /** Send each module its own speed and direction. */
  public void setModuleStates(SwerveModuleState[] states) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    // Scaling them together keeps the robot moving in the direction asked, only slower. On a
    // path that shows up as the robot falling behind the ghost.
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

  /**
   * A command that drives with the given (usually joystick) inputs until it is interrupted.
   *
   * <p>The inputs are suppliers: functions the command calls every loop to get fresh values.
   * {@code run(...)} makes a command that requires this subsystem and repeats every 20 ms; it never
   * ends on its own, which is what a default command wants.
   */
  public Command driveCommand(
      DoubleSupplier xMetersPerSecond,
      DoubleSupplier yMetersPerSecond,
      DoubleSupplier omegaRadiansPerSecond,
      BooleanSupplier fieldRelative) {
    return run(() ->
            drive(
                xMetersPerSecond.getAsDouble(),
                yMetersPerSecond.getAsDouble(),
                omegaRadiansPerSecond.getAsDouble(),
                fieldRelative.getAsBoolean()))
        .withName("Drive");
  }

  /** The drivetrain's kinematics, which path generation needs to respect each module's limits. */
  public SwerveDriveKinematics getKinematics() {
    return kinematics;
  }

  /** Show a path on the field in AdvantageScope. */
  public void showPath(Pose2d[] poses) {
    pathPublisher.set(poses);
  }

  /** Show where the robot should be on the path right now. */
  public void showPathTarget(Pose2d target) {
    pathTargetPublisher.set(target);
  }

  /** Where odometry thinks the robot is on the field. */
  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  /** Move the robot's idea of where it is, for example at the start of an autonomous routine. */
  public void resetPose(Pose2d pose) {
    // The gyro keeps its own angle; odometry remembers the difference between the gyro and the
    // new pose, and applies it from now on.
    odometry.resetPosition(gyroAngle, getModulePositions(), pose);
  }

  /** Make the direction the robot faces now "forward" for field-relative driving. */
  public void resetHeading() {
    resetPose(new Pose2d(getPose().getTranslation(), Rotation2d.kZero));
  }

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

  /** Runs every loop: update odometry and publish telemetry. */
  @Override
  public void periodic() {
    // Odometry: how far each wheel rolled since last loop, turned by the gyro heading into field
    // directions, added to the pose.
    odometry.update(gyroAngle, getModulePositions());

    posePublisher.set(getPose());
    measuredStatesPublisher.set(getModuleStates());
    desiredStatesPublisher.set(getDesiredModuleStates());
    // Forward kinematics: the four measured module states back into one robot speed.
    speedsPublisher.set(kinematics.toChassisSpeeds(getModuleStates()));
    headingPublisher.set(getPose().getRotation());
  }

  /** Runs every loop in simulation only: move the simulated motors and gyro. */
  @Override
  public void simulationPeriodic() {
    // kDefaultPeriod is 0.02 s, one loop.
    for (SwerveModule module : modules) {
      module.simulate(TimedRobot.kDefaultPeriod);
    }
    // Work out how fast the robot is actually spinning from the wheels, and turn the gyro.
    // Angle = rate x time, added up every loop.
    double omega = kinematics.toChassisSpeeds(getModuleStates()).omegaRadiansPerSecond;
    gyroAngle = gyroAngle.plus(Rotation2d.fromRadians(omega * TimedRobot.kDefaultPeriod));
  }
}
