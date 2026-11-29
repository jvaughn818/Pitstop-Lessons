// Pitstop training lesson: Full Robot (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Arm.kG;
import static frc.robot.Constants.Arm.kGearing;
import static frc.robot.Constants.Arm.kLengthMeters;
import static frc.robot.Constants.Arm.kMassKg;
import static frc.robot.Constants.Arm.kMaxAccelerationRadiansPerSecondSquared;
import static frc.robot.Constants.Arm.kMaxAngleRadians;
import static frc.robot.Constants.Arm.kMaxVelocityRadiansPerSecond;
import static frc.robot.Constants.Arm.kMinAngleRadians;
import static frc.robot.Constants.Arm.kMotor;
import static frc.robot.Constants.Arm.kP;
import static frc.robot.Constants.Arm.kS;
import static frc.robot.Constants.Arm.kV;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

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

  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Arm");
  private final DoublePublisher anglePublisher = table.getDoubleTopic("AngleDegrees").publish();
  private final DoublePublisher setpointPublisher =
      table.getDoubleTopic("SetpointDegrees").publish();
  private final DoublePublisher goalPublisher = table.getDoubleTopic("GoalDegrees").publish();
  private final DoublePublisher voltsPublisher = table.getDoubleTopic("Volts").publish();

  public Arm() {
    // "At the goal" means within 2 degrees.
    controller.setTolerance(Units.degreesToRadians(2.0));
    controller.reset(getAngleRadians());
    controller.setGoal(getAngleRadians());
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    return sim.getAngleRads();
  }

  /** Whether the arm has reached its goal angle. */
  public boolean atGoal() {
    return controller.atGoal();
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    double goal =
        MathUtil.clamp(Units.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
    return runOnce(() -> controller.setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Arm to " + degrees + " deg");
  }

  @Override
  public void periodic() {
    double angle = getAngleRadians();
    if (DriverStation.isDisabled()) {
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
      volts = MathUtil.clamp(feedforward + feedback, -12.0, 12.0);
    }

    anglePublisher.set(Units.radiansToDegrees(angle));
    setpointPublisher.set(Units.radiansToDegrees(controller.getSetpoint().position));
    goalPublisher.set(Units.radiansToDegrees(controller.getGoal().position));
    voltsPublisher.set(volts);
  }

  @Override
  public void simulationPeriodic() {
    sim.setInputVoltage(volts);
    sim.update(TimedRobot.kDefaultPeriod);
  }
}
