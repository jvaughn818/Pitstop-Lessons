// Pitstop training lesson: Full Robot (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot;

import first.robot.subsystems.Arm;
import first.robot.subsystems.Elevator;
import first.robot.subsystems.Intake;
// Changed in 2027: Mechanism2d and its parts are in org.wpilib.smartdashboard (was
// edu.wpi.first.wpilibj.smartdashboard), Color8Bit in org.wpilib.util, Units in
// org.wpilib.math.util.
import org.wpilib.math.util.UnitConversions;
import org.wpilib.smartdashboard.Mechanism2d;
import org.wpilib.smartdashboard.MechanismLigament2d;
import org.wpilib.smartdashboard.MechanismRoot2d;
// Changed in 2027: Telemetry.log() publishes the drawing (was SmartDashboard.putData()).
import org.wpilib.telemetry.Telemetry;
import org.wpilib.util.Color8Bit;

/**
 * A side-view drawing of the elevator, arm and intake for AdvantageScope's Mechanism tab. A {@link
 * Mechanism2d} is a tree of line segments ("ligaments"); each one's angle is relative to the one
 * it hangs off.
 *
 * <p>This class only draws. It reads the subsystems' state and never moves anything, so you can
 * ignore it while you learn how the robot works.
 */
public class MechanismView {
  /** Drawn height of the elevator's fixed base, so a carriage at 0 m is still visible. */
  private static final double kBaseHeightMeters = 0.3;

  private static final Color8Bit kEmptyColor = new Color8Bit(128, 128, 128);
  private static final Color8Bit kHoldingColor = new Color8Bit(255, 220, 0);

  // A 1.5 m x 2.2 m canvas.
  private final Mechanism2d mechanism = new Mechanism2d(1.5, 2.2);
  private final MechanismLigament2d elevator;
  private final MechanismLigament2d arm;
  private final MechanismLigament2d intake;

  public MechanismView() {
    // The root is the fixed point everything hangs from: 0.6 m across, 0.1 m up.
    MechanismRoot2d root = mechanism.getRoot("base", 0.6, 0.1);
    // The elevator: pointing straight up (90 degrees), 10 px wide, orange.
    elevator =
        root.append(
            new MechanismLigament2d(
                "elevator", kBaseHeightMeters, 90.0, 10.0, new Color8Bit(255, 140, 0)));
    // The arm hangs off the top of the elevator, so it moves up and down with it. Blue.
    arm =
        elevator.append(
            new MechanismLigament2d(
                "arm", Constants.Arm.kLengthMeters, 0.0, 6.0, new Color8Bit(0, 140, 255)));
    // The rollers on the end of the arm: gray when empty, yellow when holding a piece.
    intake = arm.append(new MechanismLigament2d("intake", 0.1, 0.0, 14.0, kEmptyColor));
  }

  /** Redraw from the subsystems' current state. */
  public void update(Elevator elevatorSubsystem, Arm armSubsystem, Intake intakeSubsystem) {
    elevator.setLength(kBaseHeightMeters + elevatorSubsystem.getHeightMeters());
    // The elevator points straight up (90 degrees), so the arm's angle from horizontal is
    // 90 degrees less relative to it.
    arm.setAngle(UnitConversions.radiansToDegrees(armSubsystem.getAngleRadians()) - 90.0);
    intake.setColor(intakeSubsystem.hasPiece() ? kHoldingColor : kEmptyColor);
    // Changed in 2027: logged every loop with Telemetry.log(), under /Telemetry/Mechanism
    // (2026 published it once with SmartDashboard.putData()).
    Telemetry.log("Mechanism", mechanism);
  }
}
