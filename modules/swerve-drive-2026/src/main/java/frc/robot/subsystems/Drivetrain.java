// Pitstop training lesson: Swerve Drive (2026)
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
 *
 * <p>Swerve can drive in any direction while spinning. {@link SwerveDriveKinematics} turns "drive
 * this way at this speed" into a speed and direction for each module, and {@link
 * SwerveDriveOdometry} turns the wheels' motion back into where the robot is on the field.
 *
 * <p>The words to know:
 *
 * <ul>
 *   <li>{@link ChassisSpeeds}: how the whole robot moves. {@code vx} forward and {@code vy} left in
 *       meters per second, and {@code omega} spin in radians per second (counterclockwise
 *       positive).
 *   <li>{@link SwerveModuleState}: what one module does. A wheel speed in meters per second and
 *       the direction the wheel points.
 *   <li>{@link SwerveModulePosition}: how far one wheel has rolled in total, and its direction.
 *       Odometry adds these up to track the robot.
 *   <li>{@link Pose2d}: where the robot is on the field (x, y in meters) and which way it faces.
 * </ul>
 *
 * <p>Read {@link SwerveModule} after this file to see how one module reaches its state.
 */
public class Drivetrain extends SubsystemBase {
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
  // wheels are moving (see simulationPeriodic).
  private Rotation2d gyroAngle = Rotation2d.kZero;

  // Odometry: dead reckoning, like counting your steps with your eyes closed. It is only as good
  // as the wheel and gyro readings, so on a real robot it slowly drifts (wheels slip, robots get
  // bumped). Teams correct it with vision; see the Vision lesson.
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

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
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
    // Field-relative: the driver's x and y are along the field. Kinematics needs them along the
    // robot, so fromFieldRelativeSpeeds rotates them back by the robot's heading. Facing left
    // (90 deg), "drive down the field" becomes "drive to the robot's right".
    ChassisSpeeds speeds =
        fieldRelative
            ? ChassisSpeeds.fromFieldRelativeSpeeds(
                xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond, getPose().getRotation())
            : new ChassisSpeeds(xMetersPerSecond, yMetersPerSecond, omegaRadiansPerSecond);
    // Corrects the small drift you get from driving and spinning at the same time. The robot turns
    // during each 20 ms step, so a straight-line command would curve a little; discretize works
    // out the speeds that land exactly where you asked by the end of the step.
    speeds = ChassisSpeeds.discretize(speeds, TimedRobot.kDefaultPeriod);
    if (Math.abs(speeds.vxMetersPerSecond) < 1e-3
        && Math.abs(speeds.vyMetersPerSecond) < 1e-3
        && Math.abs(speeds.omegaRadiansPerSecond) < 1e-3) {
      // With no input, keep the wheels pointing where they are instead of snapping them straight.
      stop();
      return;
    }
    // Inverse kinematics: one ChassisSpeeds for the robot in, four SwerveModuleStates out, in the
    // same front-left, front-right, back-left, back-right order as the modules.
    setModuleStates(kinematics.toSwerveModuleStates(speeds));
  }

  /** Send each module its own speed and direction. */
  public void setModuleStates(SwerveModuleState[] states) {
    // If any wheel would go faster than it can, slow all of them down by the same amount.
    // Scaling them together keeps the ratios between wheels, so the robot still moves in the
    // direction you asked, only slower. Clipping one wheel alone would bend the path.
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
    // Keep the position, set the heading to 0. Field-relative driving uses the pose's heading,
    // so whatever way the robot faces now becomes "down the field".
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
    // Odometry: compare each wheel's distance and angle with last loop's to get how far the robot
    // moved (forward kinematics), turn that by the gyro heading into field directions, and add it
    // to the pose. The gyro, not the wheels, decides the heading, because wheels slip when
    // spinning.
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
