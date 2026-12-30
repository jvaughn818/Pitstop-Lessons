// Pitstop training lesson: PathPlanner Autos (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Arm.kG;
import static first.robot.Constants.Arm.kGearing;
import static first.robot.Constants.Arm.kLengthMeters;
import static first.robot.Constants.Arm.kMassKg;
import static first.robot.Constants.Arm.kMaxAccelerationRadiansPerSecondSquared;
import static first.robot.Constants.Arm.kMaxAngleRadians;
import static first.robot.Constants.Arm.kMaxVelocityRadiansPerSecond;
import static first.robot.Constants.Arm.kMinAngleRadians;
import static first.robot.Constants.Arm.kMotor;
import static first.robot.Constants.Arm.kP;
import static first.robot.Constants.Arm.kS;
import static first.robot.Constants.Arm.kV;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.Units;
// Changed in 2027: RobotState (was DriverStation) and Telemetry (was hand-made publishers), as in
// Elevator.
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;

/**
 * An arm that turns to an angle with a motion profile, PID, and feedforward.
 *
 * <p>The same idea as the {@link Elevator}, with one difference: gravity's pull on an arm depends
 * on its angle. It pulls hardest when the arm is level and not at all when it points straight up,
 * so the gravity feedforward is {@code kG * cos(angle)}.
 *
 * <p>Read {@link Elevator} first; this file follows it line for line, so only the differences are
 * explained here. The arm rides on the elevator's carriage, and the {@link Intake} rollers sit on
 * its end.
 */
public class Arm extends SubsystemBase {
  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          kMotor,
          kGearing,
          // Moment of inertia: how hard the arm is to spin up. estimateMOI treats it as a rod.
          SingleJointedArmSim.estimateMOI(kLengthMeters, kMassKg),
          kLengthMeters,
          kMinAngleRadians,
          kMaxAngleRadians,
          true, // simulate gravity
          kMinAngleRadians); // start hanging at the lowest angle

  // Angles inside the code are radians, the unit WPILib's math uses. Degrees appear only where
  // people read them: the positions in Constants and the published graphs.
  private final ProfiledPIDController controller =
      new ProfiledPIDController(
          kP,
          0.0,
          0.0,
          new TrapezoidProfile.Constraints(
              kMaxVelocityRadiansPerSecond, kMaxAccelerationRadiansPerSecondSquared));

  private double volts = 0.0;

  public Arm() {
    // "At the goal" means within 2 degrees.
    controller.setTolerance(Units.degreesToRadians(2.0));
    controller.reset(getAngleRadians());
    controller.setGoal(getAngleRadians());
    // NetworkTables normally skips a value that hasn't changed, so a value that holds still
    // arrives as far-apart points and AdvantageScope draws a slow ramp between them.
    // keepDuplicates() sends every loop's value, so the graphs show steps.
    Telemetry.keepDuplicates("Arm/AngleDegrees");
    Telemetry.keepDuplicates("Arm/SetpointDegrees");
    Telemetry.keepDuplicates("Arm/GoalDegrees");
    Telemetry.keepDuplicates("Arm/Volts");
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    // Changed in 2027: getAngle() (was getAngleRads()). Still radians.
    return sim.getAngle();
  }

  /** Whether the arm has reached its goal angle. */
  public boolean atGoal() {
    return controller.atGoal();
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    // Changed in 2027: Java's Math.clamp (WPILib's MathUtil has no clamp).
    double goal =
        Math.clamp(Units.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
    return runOnce(() -> controller.setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Arm to " + degrees + " deg");
  }

  @Override
  public void periodic() {
    double angle = getAngleRadians();
    // Changed in 2027: RobotState.isDisabled() (was DriverStation.isDisabled()).
    if (RobotState.isDisabled()) {
      // Disabled: the motor is off. Restart the plan from wherever the arm ends up.
      controller.reset(angle);
      controller.setGoal(angle);
      volts = 0.0;
    } else {
      double feedback = controller.calculate(angle);
      TrapezoidProfile.State setpoint = controller.getSetpoint();
      // The one real difference from the elevator: kG is scaled by cos(angle). Level (0 degrees)
      // needs all of kG; straight up (90 degrees) needs none.
      double feedforward =
          kS * Math.signum(setpoint.velocity)
              + kG * Math.cos(setpoint.position)
              + kV * setpoint.velocity;
      volts = Math.clamp(feedforward + feedback, -12.0, 12.0);
    }

    // Changed in 2027: Telemetry.log() under /Telemetry/Arm/ (was a DoublePublisher per topic).
    Telemetry.log("Arm/AngleDegrees", Units.radiansToDegrees(angle));
    Telemetry.log(
        "Arm/SetpointDegrees", Units.radiansToDegrees(controller.getSetpoint().position));
    Telemetry.log("Arm/GoalDegrees", Units.radiansToDegrees(controller.getGoal().position));
    Telemetry.log("Arm/Volts", volts);
  }

  @Override
  public void simulationPeriodic() {
    sim.setInputVoltage(volts);
    // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was kDefaultPeriod).
    sim.update(TimedRobot.DEFAULT_PERIOD);
  }
}
