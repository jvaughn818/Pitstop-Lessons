// Pitstop training lesson: PathPlanner Autos (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Drive.kMaxSpeedMetersPerSecond;
import static frc.robot.Constants.Path.kHeadingP;
import static frc.robot.Constants.Path.kTranslationP;
import static frc.robot.Constants.Drive.kStartingPose;
import static frc.robot.Constants.Drive.kTrackWidthMeters;
import static frc.robot.Constants.Drive.kWheelBaseMeters;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;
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
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * A four-module swerve drivetrain, created by {@code RobotContainer}.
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
  private Rotation2d gyroAngle = Rotation2d.kZero;

  // Odometry: dead reckoning from the wheels and the gyro. PathPlanner's follower trusts it
  // completely, so a wrong pose means the robot follows the path from the wrong place.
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
  // The path PathPlanner is following and where the robot should be on it right now.
  // AdvantageScope draws them as a line and a "ghost" robot.
  private final StructArrayPublisher<Pose2d> pathPublisher =
      table.getStructArrayTopic("Path", Pose2d.struct).publish();
  private final StructPublisher<Pose2d> pathTargetPublisher =
      table.getStructTopic("PathTarget", Pose2d.struct).publish();

  public Drivetrain() {
    // Odometry starts at kStartingPose and remembers the gyro and wheel readings right now, so
    // later it only counts the change from here.
    odometry = new SwerveDriveOdometry(kinematics, gyroAngle, getModulePositions(), kStartingPose);
    // Must happen before RobotContainer builds the autos: AutoBuilder can only turn a .auto file
    // into a command once it knows how to drive the robot.
    configurePathPlanner();
  }

  /**
   * Tell PathPlanner's {@link AutoBuilder} how to read and drive this robot. After this, any path
   * or auto from the PathPlanner tab can run as a command.
   *
   * <p>{@code AutoBuilder} is set up once for the whole program (it is static), which is why
   * {@code RobotContainer} can later call {@code AutoBuilder.buildAutoChooser()} without passing
   * the drivetrain in.
   */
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
      DriverStation.reportError(
          "Couldn't read PathPlanner's settings.json, so autos won't run: " + e.getMessage(),
          e.getStackTrace());
      return;
    }

    // The five things AutoBuilder needs, in order: where the robot is, how to reset that, how
    // fast it's going, how to drive it, and how hard to correct when it's off the path. "this::"
    // is a method reference: PathPlanner calls those methods itself, every loop, while a path runs.
    AutoBuilder.configure(
        this::getPose,
        this::resetPose,
        this::getRobotRelativeSpeeds,
        // PathPlanner also sends per-module feedforwards; this simple drivetrain ignores them.
        (speeds, feedforwards) -> driveRobotRelative(speeds),
        // Like FollowPath in lesson 2: drive the path's speed, plus a correction (P) for how far
        // off the robot is, and a separate P for the heading.
        new PPHolonomicDriveController(
            new PIDConstants(kTranslationP, 0.0, 0.0), new PIDConstants(kHeadingP, 0.0, 0.0)),
        config,
        // Real teams return true on the red alliance, so PathPlanner mirrors every path to the
        // other end of the field. This lesson's game only has a blue side, so never mirror.
        // TRY IT: read what this would do on a real field (DriverStation.getAlliance()).
        () -> false,
        // The subsystem every path command requires, so joystick driving stops while it runs.
        this);

    // Show the path being followed, and the spot on it the robot is chasing, in AdvantageScope.
    // PathPlanner calls these whenever a path starts and every loop while it runs.
    PathPlannerLogging.setLogActivePathCallback(
        poses -> pathPublisher.set(poses.toArray(new Pose2d[0])));
    PathPlannerLogging.setLogTargetPoseCallback(pathTargetPublisher::set);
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
    // Field-relative: x and y are along the field. Kinematics needs them along the robot, so
    // fromFieldRelativeSpeeds rotates them back by the robot's heading.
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
    // If any wheel would go faster than it can, slow all of them down by the same amount, so the
    // robot still moves in the direction asked, only slower.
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

  /** Drive at speeds relative to the robot itself (+x is the way it faces). For PathPlanner. */
  public void driveRobotRelative(ChassisSpeeds speeds) {
    // PathPlanner has already turned its field-relative plan into robot-relative speeds, so no
    // rotation here: just discretize, then kinematics.
    setModuleStates(
        kinematics.toSwerveModuleStates(
            ChassisSpeeds.discretize(speeds, TimedRobot.kDefaultPeriod)));
  }

  /** How fast the robot is actually moving, relative to itself. PathPlanner reads this. */
  public ChassisSpeeds getRobotRelativeSpeeds() {
    // Forward kinematics: the four measured module states back into one robot speed.
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** Where odometry thinks the robot is on the field. */
  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  /**
   * Move the robot's idea of where it is, for example at the start of an autonomous routine.
   * PathPlanner calls this too, with the start of the first path, when an auto has "Reset
   * odometry" turned on.
   */
  public void resetPose(Pose2d pose) {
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
