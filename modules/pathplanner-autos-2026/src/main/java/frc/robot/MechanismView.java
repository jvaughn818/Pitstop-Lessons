// Pitstop training lesson: PathPlanner Autos (2026)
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
import frc.robot.subsystems.Intake;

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
    // Published once: SmartDashboard keeps sending the drawing as its ligaments change.
    SmartDashboard.putData("Mechanism", mechanism);
  }

  /** Redraw from the subsystems' current state. */
  public void update(Elevator elevatorSubsystem, Arm armSubsystem, Intake intakeSubsystem) {
    elevator.setLength(kBaseHeightMeters + elevatorSubsystem.getHeightMeters());
    // The elevator points straight up (90 degrees), so the arm's angle from horizontal is
    // 90 degrees less relative to it.
    arm.setAngle(Units.radiansToDegrees(armSubsystem.getAngleRadians()) - 90.0);
    intake.setColor(intakeSubsystem.hasPiece() ? kHoldingColor : kEmptyColor);
  }
}
