// Pitstop training lesson: Motor Controllers: TalonFX and SPARK MAX (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color8Bit;
import frc.robot.subsystems.Arm;
import frc.robot.subsystems.Elevator;

/**
 * A side-view drawing of the elevator and arm for AdvantageScope's Mechanism tab. A {@link
 * Mechanism2d} is a tree of line segments ("ligaments"); each one's angle is relative to the one
 * it hangs off.
 *
 * <p>This class only draws. It reads the subsystems' positions and never moves anything, so you
 * can ignore it while you learn how the mechanisms work.
 */
public class MechanismView {
  /** Drawn height of the elevator's fixed base, so a carriage at 0 m is still visible. */
  private static final double kBaseHeightMeters = 0.3;

  // A 1.5 m x 2.2 m canvas.
  private final Mechanism2d mechanism = new Mechanism2d(1.5, 2.2);
  private final MechanismLigament2d elevator;
  private final MechanismLigament2d arm;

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
    // Publish it once; AdvantageScope reads the new lengths and angles every loop.
    SmartDashboard.putData("Mechanism", mechanism);
  }

  /** Redraw from the subsystems' current positions. */
  public void update(Elevator elevatorSubsystem, Arm armSubsystem) {
    elevator.setLength(kBaseHeightMeters + elevatorSubsystem.getHeightMeters());
    // The elevator points straight up (90 degrees), so the arm's angle from horizontal is
    // 90 degrees less relative to it.
    arm.setAngle(Units.radiansToDegrees(armSubsystem.getAngleRadians()) - 90.0);
  }
}
