// Pitstop training lesson: Logging and Replay with AdvantageKit (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Arm.kG;
import static frc.robot.Constants.Arm.kMaxAccelerationRadiansPerSecondSquared;
import static frc.robot.Constants.Arm.kMaxAngleRadians;
import static frc.robot.Constants.Arm.kMaxVelocityRadiansPerSecond;
import static frc.robot.Constants.Arm.kMinAngleRadians;
import static frc.robot.Constants.Arm.kP;
import static frc.robot.Constants.Arm.kS;
import static frc.robot.Constants.Arm.kV;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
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
    controller.setTolerance(Units.degreesToRadians(2.0));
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
        MathUtil.clamp(Units.degreesToRadians(degrees), kMinAngleRadians, kMaxAngleRadians);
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
    if (DriverStation.isDisabled()) {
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
      volts = MathUtil.clamp(feedforward + feedback, -12.0, 12.0);
    }

    io.setVoltage(volts);
    // Degrees in the log, because people read it. (The input angleRadians is logged already;
    // this is the same number converted, which is fine to record as an output.)
    Logger.recordOutput("Arm/AngleDegrees", Units.radiansToDegrees(angle));
    Logger.recordOutput(
        "Arm/SetpointDegrees", Units.radiansToDegrees(controller.getSetpoint().position));
    Logger.recordOutput("Arm/GoalDegrees", Units.radiansToDegrees(controller.getGoal().position));
    Logger.recordOutput("Arm/Volts", volts);
  }
}
