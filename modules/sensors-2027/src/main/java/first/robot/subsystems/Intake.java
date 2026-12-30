// Pitstop training lesson: Sensors: Encoders, Gyro and Limit Switch (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Intake.kDebounceSeconds;
import static first.robot.Constants.Intake.kEjectSeconds;
import static first.robot.Constants.Intake.kEjectVolts;
import static first.robot.Constants.Intake.kIntakeVolts;
import static first.robot.Constants.Intake.kLimitSwitchChannel;
import static first.robot.Constants.Intake.kSimSecondsToPickUp;

import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
// Changed in 2027: DigitalInput is in org.wpilib.hardware.discrete (was edu.wpi.first.wpilibj).
import org.wpilib.hardware.discrete.DigitalInput;
// Changed in 2027: Debouncer is in org.wpilib.math.filter (was edu.wpi.first.math.filter).
import org.wpilib.math.filter.Debouncer;
import org.wpilib.simulation.DIOSim;
import org.wpilib.telemetry.Telemetry;

/**
 * Rollers that pull a game piece in, and a <b>limit switch</b> at the back that the piece presses
 * once it's all the way in.
 *
 * <p>A limit switch is the simplest sensor there is: pressed or not. It's a {@link DigitalInput},
 * the same class as a beam-break sensor or a magnetic (Hall effect) sensor. This one is wired the
 * usual way, so it reads {@code true} when <i>not</i> pressed and {@code false} when pressed. That
 * catches people out, so {@link #switchPressed()} flips it once, here, and the rest of the code
 * never has to think about it.
 *
 * <p>Real switches <b>bounce</b>: for a few milliseconds after the metal contacts touch, they
 * flicker between pressed and not. The simulation does the same. A {@link Debouncer} only believes
 * a change once it has lasted {@code kDebounceSeconds}, so one press counts once.
 */
public class Intake extends SubsystemBase {
  // On a real robot this reads the switch wired to the port. In simulation it reads whatever
  // limitSwitchSim writes.
  private final DigitalInput limitSwitch = new DigitalInput(kLimitSwitchChannel);

  // BOTH: debounce the press and the release.
  private final Debouncer debouncer = new Debouncer(kDebounceSeconds, Debouncer.DebounceType.BOTH);

  /** The debounced answer, worked out once per loop in periodic(). */
  private boolean hasPiece = false;

  private double volts = 0.0;

  // ---- Simulation only -----------------------------------------------------------------------

  // Stands in for the game piece pressing the switch.
  private final DIOSim limitSwitchSim = new DIOSim(limitSwitch);

  /** Whether the simulated piece is in the intake. */
  private boolean simPieceInside = false;

  /** How long the rollers have been pulling with no piece in yet, in seconds. */
  private double simPullingSeconds = 0.0;

  /** Loops of contact bounce left to play, after the switch is pressed or released. */
  private int simBounceLoopsLeft = 0;

  public Intake() {
    // Nothing in the intake yet: the switch isn't pressed, so it reads true.
    limitSwitchSim.setValue(true);

    // Send these every loop, even when they haven't changed, so the Limit switch graph shows
    // steps instead of slow ramps (see the Drivetrain constructor).
    Telemetry.keepDuplicates("Intake/SwitchPressed");
    Telemetry.keepDuplicates("Intake/HasPiece");
    Telemetry.keepDuplicates("Intake/Volts");
  }

  /** What the switch reads right now, bounces and all. */
  public boolean switchPressed() {
    // false means pressed (see the class comment), so flip it.
    return !limitSwitch.get();
  }

  /** Whether the intake is holding a game piece: the switch, debounced. */
  public boolean hasPiece() {
    return hasPiece;
  }

  /**
   * Spin the rollers inward until the intake has a piece.
   *
   * <p>{@code startEnd} runs the first lambda when the command starts and the second when it ends,
   * for any reason, so the rollers always stop. {@code until} ends it when the sensor says so.
   */
  public Command intake() {
    return startEnd(() -> volts = kIntakeVolts, () -> volts = 0.0)
        .until(this::hasPiece)
        .withName("Intake");
  }

  /** Spin the rollers outward for kEjectSeconds, pushing the piece out. */
  public Command eject() {
    return startEnd(() -> volts = kEjectVolts, () -> volts = 0.0)
        .withTimeout(kEjectSeconds)
        .withName("Eject");
  }

  /** Every 20 ms: debounce the switch and publish what the intake is doing. */
  @Override
  public void periodic() {
    // Call the debouncer exactly once per loop: it times how long the input has stayed the same.
    hasPiece = debouncer.calculate(switchPressed());

    if (RobotState.isDisabled()) {
      volts = 0.0;
    }

    // Graph SwitchPressed and HasPiece together in the Limit switch tab to see the bounce, and the
    // debouncer ignoring it.
    Telemetry.log("Intake/SwitchPressed", switchPressed());
    Telemetry.log("Intake/HasPiece", hasPiece);
    Telemetry.log("Intake/Volts", volts);
  }

  /** Simulation only: play the game piece's part, and the switch's bounce. */
  @Override
  public void simulationPeriodic() {
    if (simBounceLoopsLeft > 0) {
      // Bouncing: flicker every loop, ending on whatever the piece is doing.
      simBounceLoopsLeft--;
      boolean pressed = (simBounceLoopsLeft % 2 == 0) == simPieceInside;
      limitSwitchSim.setValue(!pressed);
      return;
    }

    if (!simPieceInside && volts > 0.0) {
      // Pulling in: the piece reaches the switch after kSimSecondsToPickUp.
      // Changed in 2027: TimedRobot.DEFAULT_PERIOD (was kDefaultPeriod).
      simPullingSeconds += TimedRobot.DEFAULT_PERIOD;
      if (simPullingSeconds >= kSimSecondsToPickUp) {
        simPieceInside = true;
        simPullingSeconds = 0.0;
        simBounceLoopsLeft = 5;
      }
    } else if (simPieceInside && volts < 0.0) {
      // Pushing out: the piece leaves the switch, which bounces as it opens too.
      simPieceInside = false;
      simBounceLoopsLeft = 5;
    }
  }
}
