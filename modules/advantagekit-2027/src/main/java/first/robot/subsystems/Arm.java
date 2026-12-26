// Pitstop training lesson: Logging and Replay with AdvantageKit (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Arm.kG;
import static first.robot.Constants.Arm.kMaxAccelerationRadiansPerSecondSquared;
import static first.robot.Constants.Arm.kMaxAngleRadians;
import static first.robot.Constants.Arm.kMaxVelocityRadiansPerSecond;
import static first.robot.Constants.Arm.kMinAngleRadians;
import static first.robot.Constants.Arm.kP;
import static first.robot.Constants.Arm.kS;
import static first.robot.Constants.Arm.kV;

import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.math.util.UnitConversions;
// Changed in 2027: RobotState answers "is the robot disabled?" (was DriverStation).
import org.wpilib.driverstation.RobotState;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.littletonrobotics.junction.Logger;

/**
 * The Mechanisms lesson's arm, the AdvantageKit way. It follows {@link Elevator} line for line:
 * inputs in, logic from inputs only, outputs out. Gravity feedforward is {@code kG *
 * cos(angle)}, as in Mechanisms.
 */
public class Arm extends SubsystemBase {
  private final ArmIO io;
  private final ArmIOInputsAutoLogged inputs = new ArmIOInputsAutoLogged();

  private final ProfiledPIDController controller =
      new ProfiledPIDController(
          kP,
          0.0,
          0.0,
          new TrapezoidProfile.Constraints(
              kMaxVelocityRadiansPerSecond, kMaxAccelerationRadiansPerSecondSquared));

  public Arm(ArmIO io) {
    this.io = io;
    controller.setTolerance(UnitConversions.degreesToRadians(2.0));
    // No inputs have been read yet, so there's no angle to start the plan from. The robot starts
    // disabled, and periodic() resets the plan to the real angle while it is.
  }

  /** The arm's angle from horizontal, in radians (up is positive). */
  public double getAngleRadians() {
    return inputs.angleRadians;
  }

  public boolean atGoal() {
    return controller.atGoal();
  }

  /** A command that turns to {@code degrees} and finishes when it gets there. */
  public Command moveTo(double degrees) {
    double goal =
        Math.clamp(UnitConversions.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
    return runOnce(() -> controller.setGoal(goal))
        .andThen(Commands.waitUntil(this::atGoal))
        .withName("Arm to " + degrees + " deg");
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Arm", inputs);

    double angle = getAngleRadians();
    double volts;
    if (RobotState.isDisabled()) {
      controller.reset(angle);
      controller.setGoal(angle);
      volts = 0.0;
    } else {
      double feedback = controller.calculate(angle);
      TrapezoidProfile.State setpoint = controller.getSetpoint();
      double feedforward =
          kS * Math.signum(setpoint.velocity)
              + kG * Math.cos(setpoint.position)
              + kV * setpoint.velocity;
      volts = Math.clamp(feedforward + feedback, -12.0, 12.0);
    }

    io.setVoltage(volts);
    // Degrees in the log, because people read it. (The input angleRadians is logged already;
    // this is the same number converted, which is fine to record as an output.)
    Logger.recordOutput("Arm/AngleDegrees", UnitConversions.radiansToDegrees(angle));
    Logger.recordOutput(
        "Arm/SetpointDegrees", UnitConversions.radiansToDegrees(controller.getSetpoint().position));
    Logger.recordOutput("Arm/GoalDegrees", UnitConversions.radiansToDegrees(controller.getGoal().position));
    Logger.recordOutput("Arm/Volts", volts);
  }
}
