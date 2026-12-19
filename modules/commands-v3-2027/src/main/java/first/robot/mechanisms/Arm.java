// Pitstop training lesson: Commands v3: Elevator and Arm (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.mechanisms;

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

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.telemetry.Telemetry;

/**
 * An arm that turns to an angle with a motion profile, PID, and feedforward.
 *
 * <p>Read {@link Elevator} first; this file follows it line for line. The one difference is
 * gravity: it pulls hardest when the arm is level and not at all when it points straight up, so
 * the gravity feedforward is {@code kG * cos(angle)}.
 */
public class Arm implements Mechanism {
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

  private final ProfiledPIDController controller =
      new ProfiledPIDController(
          kP,
          0.0,
          0.0,
          new TrapezoidProfile.Constraints(
              kMaxVelocityRadiansPerSecond, kMaxAccelerationRadiansPerSecondSquared));

  private double volts = 0.0;

  public Arm() {
    controller.setTolerance(UnitConversions.degreesToRadians(2.0));
    controller.reset(getAngleRadians());
    controller.setGoal(getAngleRadians());
    setDefaultCommand(hold());
    Scheduler.getDefault().addPeriodic(this::update);
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    return sim.getAngle();
  }

  /** Whether the arm has reached its goal angle. */
  public boolean atGoal() {
    return controller.atGoal();
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    double goal =
        Math.clamp(UnitConversions.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
    return run(coroutine -> {
          controller.setGoal(goal);
          do {
            steer();
            coroutine.yield();
          } while (!atGoal());
        })
        .named("Arm to " + degrees + " deg");
  }

  /** The default command: hold the last goal angle. */
  public Command hold() {
    return runRepeatedly(this::steer)
        .withPriority(Command.DEFAULT_PRIORITY - 1)
        .named("Arm hold");
  }

  private void steer() {
    double angle = getAngleRadians();
    double feedback = controller.calculate(angle);
    TrapezoidProfile.State setpoint = controller.getSetpoint();
    // The one real difference from the elevator: kG is scaled by cos(angle).
    double feedforward =
        kS * Math.signum(setpoint.velocity)
            + kG * Math.cos(setpoint.position)
            + kV * setpoint.velocity;
    volts = Math.clamp(feedforward + feedback, -12.0, 12.0);
  }

  private void update() {
    double angle = getAngleRadians();
    if (RobotState.isDisabled()) {
      controller.reset(angle);
      controller.setGoal(angle);
      volts = 0.0;
    }

    Telemetry.log("Arm/AngleDegrees", UnitConversions.radiansToDegrees(angle));
    Telemetry.log(
        "Arm/SetpointDegrees", UnitConversions.radiansToDegrees(controller.getSetpoint().position));
    Telemetry.log("Arm/GoalDegrees", UnitConversions.radiansToDegrees(controller.getGoal().position));
    Telemetry.log("Arm/Volts", volts);

    if (RobotBase.isSimulation()) {
      sim.setInputVoltage(volts);
      sim.update(TimedRobot.DEFAULT_PERIOD);
    }
  }
}
