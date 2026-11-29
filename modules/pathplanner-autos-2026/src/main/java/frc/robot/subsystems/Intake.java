// Pitstop training lesson: PathPlanner Autos (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot.subsystems;

import static frc.robot.Constants.Intake.kBeamBreakChannel;
import static frc.robot.Constants.Intake.kEjectVolts;
import static frc.robot.Constants.Intake.kGearing;
import static frc.robot.Constants.Intake.kGrabRadiansPerSecond;
import static frc.robot.Constants.Intake.kIntakeVolts;
import static frc.robot.Constants.Intake.kMomentOfInertia;
import static frc.robot.Constants.Intake.kMotor;

import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.BooleanSupplier;

/**
 * Rollers that pull a game piece in and push it out, with a beam-break sensor that tells us
 * whether we are holding one.
 *
 * <p>The sensor is a {@link DigitalInput}, just like on a real robot: a beam of light across the
 * intake that reads {@code true} while nothing blocks it, and {@code false} when a piece breaks it.
 *
 * <p>In simulation there is no real game piece to break the beam, so {@link #simulationPeriodic}
 * plays its part through {@link DIOSim}: it breaks the beam when the rollers pull in a piece that
 * is within reach, and clears it when they push the piece out. The rest of the code can't tell
 * the difference.
 *
 * <p>The intake sits on the end of the {@link Arm}. {@link frc.robot.RobotContainer} combines its
 * {@link #intake()} and {@link #eject()} commands with the elevator and arm positions to pick up
 * and score pieces.
 */
public class Intake extends SubsystemBase {
  // On a real robot this reads the sensor wired to the DIO port. In simulation it reads whatever
  // beamBreakSim sets.
  private final DigitalInput beamBreak = new DigitalInput(kBeamBreakChannel);

  // The rollers' physics model: a motor spinning a light load. They take a moment to spin up.
  private final DCMotorSim rollerSim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(kMotor, kMomentOfInertia, kGearing), kMotor);

  private double volts = 0.0;

  // Simulation only: stands in for the game piece breaking the beam.
  private final DIOSim beamBreakSim = new DIOSim(beamBreak);
  // Asked every loop: is there a piece the rollers could grab? RobotContainer sets it, because
  // only it knows where the robot is and where the arm points.
  private BooleanSupplier pieceInReach = () -> false;

  private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Intake");
  private final BooleanPublisher hasPiecePublisher = table.getBooleanTopic("HasPiece").publish();
  private final DoublePublisher rollerSpeedPublisher =
      table.getDoubleTopic("RollerRadPerSec").publish();
  private final DoublePublisher voltsPublisher = table.getDoubleTopic("Volts").publish();

  /** Whether the intake is holding a game piece. */
  public boolean hasPiece() {
    // A broken beam means a piece is in the way.
    return !beamBreak.get();
  }

  /**
   * A command that spins the rollers inward and finishes once it has a piece.
   *
   * <p>{@code startEnd} runs the first lambda when the command starts and the second when it ends,
   * for any reason: it finished, timed out, or the button was let go. So the rollers always stop.
   */
  public Command intake() {
    return startEnd(() -> volts = kIntakeVolts, () -> volts = 0.0)
        .until(this::hasPiece)
        .withName("Intake");
  }

  /** A command that spins the rollers outward and finishes once the piece is gone. */
  public Command eject() {
    // Same shape as intake(), the other way round.
    return startEnd(() -> volts = kEjectVolts, () -> volts = 0.0)
        .until(() -> !hasPiece())
        .withName("Eject");
  }

  /** Simulation only: whether a piece is close enough for the rollers to grab. */
  public void setPieceInReach(BooleanSupplier pieceInReach) {
    this.pieceInReach = pieceInReach;
  }

  /** Simulation only: start holding a piece, as if it were loaded by hand before the match. */
  public void simulatePreload() {
    beamBreakSim.setValue(false);
  }

  /** Every 20 ms: publish what the intake is doing, for AdvantageScope's Intake & Score tab. */
  @Override
  public void periodic() {
    hasPiecePublisher.set(hasPiece());
    rollerSpeedPublisher.set(rollerSim.getAngularVelocityRadPerSec());
    voltsPublisher.set(volts);
  }

  /** Simulation only: spin the rollers' model, and play the game piece's part. */
  @Override
  public void simulationPeriodic() {
    rollerSim.setInputVoltage(volts);
    rollerSim.update(TimedRobot.kDefaultPeriod);

    // Pretend a piece goes in or out only once the rollers are really spinning, in rad/s, not the
    // moment the voltage changes.
    double speed = rollerSim.getAngularVelocityRadPerSec();
    if (!hasPiece() && speed > kGrabRadiansPerSecond && pieceInReach.getAsBoolean()) {
      beamBreakSim.setValue(false); // Pulled a piece in: the beam is broken.
    } else if (hasPiece() && speed < -kGrabRadiansPerSecond) {
      beamBreakSim.setValue(true); // Pushed it out: the beam is clear again.
    }
  }
}
