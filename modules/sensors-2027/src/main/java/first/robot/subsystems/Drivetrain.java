// Pitstop training lesson: Sensors: Encoders, Gyro and Limit Switch (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Drive.kDistanceP;
import static first.robot.Constants.Drive.kEncoderPulsesPerRevolution;
import static first.robot.Constants.Drive.kDistanceToleranceMeters;
import static first.robot.Constants.Drive.kHeadingP;
import static first.robot.Constants.Drive.kLeftEncoderChannelA;
import static first.robot.Constants.Drive.kLeftEncoderChannelB;
import static first.robot.Constants.Drive.kMaxAutoVolts;
import static first.robot.Constants.Drive.kMetersPerPulse;
import static first.robot.Constants.Drive.kRightEncoderChannelA;
import static first.robot.Constants.Drive.kRightEncoderChannelB;
import static first.robot.Constants.Drive.kSimRightSideStrength;
import static first.robot.Constants.Drive.kStartingPose;
import static first.robot.Constants.Drive.kTurnD;
import static first.robot.Constants.Drive.kTurnP;
import static first.robot.Constants.Drive.kTurnRateToleranceDegreesPerSecond;
import static first.robot.Constants.Drive.kTurnToleranceDegrees;

import java.util.function.DoubleSupplier;
// Changed in 2027: the command library is org.wpilib.command2 (was
// edu.wpi.first.wpilibj2.command).
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.drive.DifferentialDrive;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: SystemCore has a gyro built in, OnboardIMU. In 2026 teams bought one (a
// Pigeon 2 or navX) and used its vendor library, or WPILib's ADXRS450_Gyro or AnalogGyro.
import org.wpilib.hardware.imu.OnboardIMU;
// Changed in 2027: the encoder class is QuadratureEncoder in org.wpilib.hardware.rotation (was
// Encoder in edu.wpi.first.wpilibj).
import org.wpilib.hardware.rotation.QuadratureEncoder;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.DifferentialDriveOdometry;
import org.wpilib.simulation.DifferentialDrivetrainSim;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotGearing;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotMotor;
import org.wpilib.simulation.DifferentialDrivetrainSim.KitbotWheelSize;
import org.wpilib.simulation.DifferentialDrivetrainSim.State;
import org.wpilib.simulation.OnboardIMUSim;
// Changed in 2027: QuadratureEncoderSim (was EncoderSim).
import org.wpilib.simulation.QuadratureEncoderSim;
// Changed in 2027: Telemetry.log() replaces the NetworkTables publishers 2026 set up by hand.
import org.wpilib.telemetry.Telemetry;

/**
 * A tank drive (two wheels a side, like the kit of parts robot) that knows where it is from its
 * sensors.
 *
 * <ul>
 *   <li>Two <b>encoders</b> ({@link QuadratureEncoder}), one per side, count how far each side's
 *       wheels have rolled. That answers "how far have we driven?"
 *   <li>The <b>gyro</b> ({@link OnboardIMU}) measures which way the robot faces. That answers
 *       "which way are we pointing?" Wheels slip when a robot turns, so the gyro is much better at
 *       this than the encoders.
 *   <li><b>Odometry</b> ({@link DifferentialDriveOdometry}) combines the two, every loop, into a
 *       position on the field: the robot in AdvantageScope's Field tab.
 * </ul>
 *
 * <p>Read the sensors first (the fields and getters at the top), then the commands that use them:
 * {@link #driveDistance} stops when the encoders say it has gone far enough, and {@link #turnBy}
 * stops when the gyro says it faces the right way.
 */
public class Drivetrain extends SubsystemBase {
  // ---- Sensors -------------------------------------------------------------------------------

  // An encoder sends pulses as its shaft turns, on two wires (A and B). The order the pulses
  // arrive in tells it which way the shaft is turning, so it can count up or down.
  private final QuadratureEncoder leftEncoder =
      new QuadratureEncoder(kLeftEncoderChannelA, kLeftEncoderChannelB);
  private final QuadratureEncoder rightEncoder =
      new QuadratureEncoder(kRightEncoderChannelA, kRightEncoderChannelB);

  // SystemCore's built-in gyro. FLAT: SystemCore is mounted flat on the robot, label up.
  private final OnboardIMU imu = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

  // Odometry adds up the encoder distances and the gyro heading into a position on the field.
  private final DifferentialDriveOdometry odometry;

  // ---- Control -------------------------------------------------------------------------------

  // Turning to an angle uses WPILib's PIDController, which also knows that angles wrap around:
  // from 170 degrees, the quickest way to -170 is 20 degrees further, not 340 back.
  private final PIDController turnController = new PIDController(kTurnP, 0.0, kTurnD);

  /** Where driveDistance() is heading, as the average of the two encoders, in meters. */
  private double distanceGoal = 0.0;

  /** The heading driveDistance() holds and turnBy() turns to. */
  private Rotation2d headingGoal = Rotation2d.ZERO;

  /** The voltage periodic() decided on for each side; simulationPeriodic() feeds it in. */
  private double leftVolts = 0.0;

  private double rightVolts = 0.0;

  // ---- Simulation only -----------------------------------------------------------------------

  // The physics of a kitbot: two CIMs a side, 8.45:1 gearboxes, 6 inch wheels. On a real robot
  // this is the robot itself. null: no sensor noise.
  private final DifferentialDrivetrainSim sim =
      DifferentialDrivetrainSim.createKitbotSim(
          KitbotMotor.DUAL_CIM_PER_SIDE, KitbotGearing.RATIO_8P45, KitbotWheelSize.SIX_INCH, null);

  // These "sim" objects write the values the real sensors read. Nothing else in the code changes
  // between simulation and a real robot: it reads leftEncoder, rightEncoder and imu either way.
  private final QuadratureEncoderSim leftEncoderSim = new QuadratureEncoderSim(leftEncoder);
  private final QuadratureEncoderSim rightEncoderSim = new QuadratureEncoderSim(rightEncoder);

  // The simulated robot's real wheels are 6 inches, whatever Constants says. The simulator works
  // out the pulses from these, so a wrong kWheelDiameterMeters gives wrong distances, as it
  // would on a real robot.
  private static final double kSimMetersPerPulse =
      Math.PI * KitbotWheelSize.SIX_INCH.value / kEncoderPulsesPerRevolution;

  // Picking the robot up and putting it down (resetPose) doesn't turn its wheels, so the encoders
  // keep counting from where they were. These carry their distance across the move.
  private double simLeftCarriedMeters = 0.0;
  private double simRightCarriedMeters = 0.0;

  public Drivetrain() {
    // Without this an encoder only counts pulses. With it, getDistance() returns meters.
    leftEncoder.setDistancePerPulse(kMetersPerPulse);
    rightEncoder.setDistancePerPulse(kMetersPerPulse);

    // Put the simulated robot on its starting spot, and the sensors in step with it.
    sim.setPose(kStartingPose);
    copySimulationToSensors();

    // Odometry remembers the readings right now as "the robot is at kStartingPose". From here on
    // it adds up how much they change.
    odometry =
        new DifferentialDriveOdometry(
            getHeading(), getLeftMeters(), getRightMeters(), kStartingPose);

    turnController.enableContinuousInput(-Math.PI, Math.PI);
    turnController.setTolerance(
        Math.toRadians(kTurnToleranceDegrees), Math.toRadians(kTurnRateToleranceDegreesPerSecond));

    // NetworkTables normally skips a value that hasn't changed since the last loop, so a goal
    // that stays put for a minute arrives as two far-apart points, and AdvantageScope draws a
    // slow ramp between them. keepDuplicates() sends every loop's value, so the graphs show steps.
    for (String name :
        new String[] {
          "Drivetrain/LeftVolts",
          "Drivetrain/RightVolts",
          "Encoders/LeftCount",
          "Encoders/LeftMeters",
          "Encoders/RightMeters",
          "Encoders/AverageMeters",
          "Encoders/DistanceGoal",
          "Gyro/HeadingDegrees",
          "Gyro/GoalDegrees"
        }) {
      Telemetry.keepDuplicates(name);
    }
  }

  // ---- Reading the sensors -------------------------------------------------------------------

  /** How far the left wheels have rolled since the robot turned on, in meters. */
  public double getLeftMeters() {
    return leftEncoder.getDistance();
  }

  /** How far the right wheels have rolled since the robot turned on, in meters. */
  public double getRightMeters() {
    return rightEncoder.getDistance();
  }

  /** How far the robot has driven: the average of the two sides, in meters. */
  public double getAverageMeters() {
    return (getLeftMeters() + getRightMeters()) / 2.0;
  }

  /** How fast the robot is driving, in meters per second. */
  public double getAverageMetersPerSecond() {
    return (leftEncoder.getRate() + rightEncoder.getRate()) / 2.0;
  }

  /** Which way the gyro says the robot faces. Counterclockwise is positive. */
  public Rotation2d getHeading() {
    return imu.getRotation2d();
  }

  /** Where odometry thinks the robot is on the field. */
  public Pose2d getPose() {
    return odometry.getPose();
  }

  // ---- Commands ------------------------------------------------------------------------------

  /**
   * Drive with the sticks: {@code forward} and {@code turn} from -1 to 1 (counterclockwise turn
   * positive). Runs until something else needs the drivetrain.
   */
  public Command driveCommand(DoubleSupplier forward, DoubleSupplier turn) {
    return run(() -> {
          // arcadeDriveIK turns "this much forward, this much turn" into a speed for each side,
          // from -1 to 1. true: square the inputs, so small stick movements are gentler.
          DifferentialDrive.WheelVelocities wheels =
              DifferentialDrive.arcadeDriveIK(forward.getAsDouble(), turn.getAsDouble(), true);
          setVolts(wheels.left * 12.0, wheels.right * 12.0);
        })
        .withName("Drive");
  }

  /**
   * Drive {@code meters} forward (negative: backward) in a straight line, then stop. Finishes
   * when the encoders say the robot has gone far enough.
   */
  public Command driveDistance(double meters) {
    return runOnce(
            () -> {
              // The encoders count from when the robot turned on, so the goal is "where we are
              // now, plus meters". Hold the heading we have right now.
              distanceGoal = getAverageMeters() + meters;
              headingGoal = getHeading();
            })
        .andThen(
            run(
                () -> {
                  // Encoders: drive harder the further there is to go.
                  double distanceToGo = distanceGoal - getAverageMeters();
                  double forwardVolts =
                      Math.clamp(kDistanceP * distanceToGo, -kMaxAutoVolts, kMaxAutoVolts);
                  // Gyro: if the robot swings off course, push one side harder to steer back.
                  double offCourse = headingGoal.minus(getHeading()).getRadians();
                  double steerVolts = kHeadingP * offCourse;
                  setVolts(forwardVolts - steerVolts, forwardVolts + steerVolts);
                }))
        // Done once we're within tolerance and have stopped rolling.
        .until(
            () ->
                Math.abs(distanceGoal - getAverageMeters()) < kDistanceToleranceMeters
                    && Math.abs(getAverageMetersPerSecond()) < 0.05)
        .finallyDo(this::stop)
        .withName("Drive " + meters + " m");
  }

  /**
   * Turn on the spot by {@code degrees} (counterclockwise positive), then stop. Finishes when the
   * gyro says the robot faces the right way.
   */
  public Command turnBy(double degrees) {
    return runOnce(
            () -> {
              headingGoal = getHeading().plus(Rotation2d.fromDegrees(degrees));
              turnController.reset();
              turnController.setSetpoint(headingGoal.getRadians());
            })
        .andThen(
            run(
                () -> {
                  // PID on the gyro's heading: positive volts turn counterclockwise, so the left
                  // side drives backward and the right side forward.
                  double turnVolts =
                      Math.clamp(
                          turnController.calculate(getHeading().getRadians()),
                          -kMaxAutoVolts,
                          kMaxAutoVolts);
                  setVolts(-turnVolts, turnVolts);
                }))
        .until(turnController::atSetpoint)
        .finallyDo(this::stop)
        .withName("Turn " + degrees + " deg");
  }

  // ---- Everything else -----------------------------------------------------------------------

  /** Stop both sides. */
  public void stop() {
    setVolts(0.0, 0.0);
  }

  /**
   * Tell odometry the robot is at {@code pose}, for example at the start of an auto. In
   * simulation this also carries the simulated robot there, as if you'd picked it up and put it
   * down on that spot.
   */
  public void resetPose(Pose2d pose) {
    double leftBefore = sim.getState(State.LEFT_POSITION);
    double rightBefore = sim.getState(State.RIGHT_POSITION);
    sim.setPose(pose);
    simLeftCarriedMeters += leftBefore - sim.getState(State.LEFT_POSITION);
    simRightCarriedMeters += rightBefore - sim.getState(State.RIGHT_POSITION);
    copySimulationToSensors();
    odometry.resetPosition(getHeading(), getLeftMeters(), getRightMeters(), pose);
  }

  private void setVolts(double left, double right) {
    // A battery gives about 12 V, so never ask for more.
    leftVolts = Math.clamp(left, -12.0, 12.0);
    rightVolts = Math.clamp(right, -12.0, 12.0);
  }

  /** Every 20 ms, in every mode: update odometry and publish the sensors for AdvantageScope. */
  @Override
  public void periodic() {
    if (RobotState.isDisabled()) {
      // Disabled: the motors are off, whatever the last command asked for.
      stop();
    }

    // Odometry: how far each side rolled since last loop, and the gyro heading, give how far the
    // robot moved and in which direction.
    odometry.update(getHeading(), getLeftMeters(), getRightMeters());

    // Changed in 2027: Telemetry.log(name, value, struct) every loop (was a StructPublisher
    // field per value and publisher.set(value)). Each value appears under /Telemetry/.
    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log("Drivetrain/LeftVolts", leftVolts);
    Telemetry.log("Drivetrain/RightVolts", rightVolts);

    // The raw count is what the encoder really measures: pulses. getDistance() is just that
    // count times kMetersPerPulse.
    Telemetry.log("Encoders/LeftCount", leftEncoder.get());
    Telemetry.log("Encoders/LeftMeters", getLeftMeters());
    Telemetry.log("Encoders/RightMeters", getRightMeters());
    Telemetry.log("Encoders/AverageMeters", getAverageMeters());
    Telemetry.log("Encoders/DistanceGoal", distanceGoal);

    Telemetry.log("Gyro/HeadingDegrees", getHeading().getDegrees());
    Telemetry.log("Gyro/GoalDegrees", headingGoal.getDegrees());
  }

  /** Simulation only: move the simulated robot, then write what its sensors would read. */
  @Override
  public void simulationPeriodic() {
    sim.setInputs(leftVolts, rightVolts * kSimRightSideStrength);
    // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was kDefaultPeriod).
    sim.update(TimedRobot.DEFAULT_PERIOD);
    copySimulationToSensors();

    // Where the simulated robot really is: the ghost on the Field tab. A real robot can't know
    // this, which is the whole point of sensors.
    Telemetry.log("Drivetrain/TruePose", simTruePose(), Pose2d.struct);
  }

  // The simulator's own state. (Its getPose() and getHeading() only catch up at the next
  // update(), so right after setPose() they'd still say where the robot was.)
  private Pose2d simTruePose() {
    return new Pose2d(
        sim.getState(State.X),
        sim.getState(State.Y),
        Rotation2d.fromRadians(sim.getState(State.HEADING)));
  }

  private void copySimulationToSensors() {
    // An encoder counts pulses: distance rolled / distance per pulse of the real wheel.
    double left = simLeftCarriedMeters + sim.getState(State.LEFT_POSITION);
    double right = simRightCarriedMeters + sim.getState(State.RIGHT_POSITION);
    leftEncoderSim.setCount((int) Math.round(left / kSimMetersPerPulse));
    rightEncoderSim.setCount((int) Math.round(right / kSimMetersPerPulse));
    // The rate is reported in the code's units, so scale it the same way.
    double rateScale = kMetersPerPulse / kSimMetersPerPulse;
    leftEncoderSim.setRate(sim.getState(State.LEFT_VELOCITY) * rateScale);
    rightEncoderSim.setRate(sim.getState(State.RIGHT_VELOCITY) * rateScale);
    // A real gyro reads 0 when it turns on, whichever way the robot faces, and from then on
    // measures how far the robot has turned. The robot turned on facing kStartingPose's heading.
    OnboardIMUSim.setYaw(
        sim.getState(State.HEADING) - kStartingPose.getRotation().getRadians());
  }
}
