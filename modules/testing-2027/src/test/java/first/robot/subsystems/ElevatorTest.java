// Pitstop training lesson: Testing (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

package first.robot.subsystems;

import static first.robot.Constants.Elevator.kMaxHeightMeters;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
// Changed in 2027: the commands come from org.wpilib.command2 (was edu.wpi.first.wpilibj2.command),
// HAL from org.wpilib.hardware.hal (was edu.wpi.first.hal), and the simulation helpers from
// org.wpilib.simulation (was edu.wpi.first.wpilibj.simulation).
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Tests the real {@link Elevator} in simulation: build it, enable the robot, run a command, and
 * check where the carriage ends up. The test plays the robot's 20 ms loop itself, so seconds of
 * robot time take milliseconds.
 *
 * <p>JUnit makes a new {@code ElevatorTest} for every test method, and runs them in this order:
 * {@code @BeforeEach} ({@link #setUp()}), the {@code @Test} method, then {@code @AfterEach}
 * ({@link #tearDown()}). So every test gets a fresh elevator at the bottom, and no test can leave
 * something behind that breaks the next one.
 *
 * <p>The package is {@code first.robot.subsystems}, the same as {@link Elevator}, so the test can
 * use it without an import.
 */
class ElevatorTest {
  private Elevator elevator;

  @BeforeEach
  void setUp() {
    // Start the simulated robot hardware, then enable it as if from the Driver Station.
    // Subsystems only drive their motors when the robot is enabled.
    // Changed in 2027: HAL.initialize() takes no arguments (was HAL.initialize(500, 0)).
    HAL.initialize();
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    elevator = new Elevator();
  }

  @AfterEach
  void tearDown() {
    // Forget this test's subsystem and commands, so the next test starts clean. The
    // CommandScheduler is shared by the whole program, so without this the old elevator would
    // still be registered when the next test runs.
    CommandScheduler.getInstance().cancelAll();
    CommandScheduler.getInstance().unregisterAllSubsystems();
  }

  /** Runs the robot loop (scheduler, subsystems, simulator) for {@code seconds} of robot time. */
  private void runFor(double seconds) {
    // One pass of this loop is one 20 ms robot loop. CommandScheduler.run() calls the
    // subsystems' periodic() and simulationPeriodic(), the same as Robot.robotPeriodic() does.
    // SimHooks.stepTiming moves the robot's clock forward 20 ms without waiting for it.
    for (int i = 0; i < Math.round(seconds / 0.02); i++) {
      DriverStationSim.notifyNewData();
      CommandScheduler.getInstance().run();
      SimHooks.stepTiming(0.02);
    }
  }

  @Test
  void startsAtTheBottom() {
    // The third number is the tolerance: within 1 cm of 0 counts as the bottom.
    assertEquals(0.0, elevator.getHeightMeters(), 0.01);
  }

  // Arrange, act, assert: set up a command, let the robot run, then check what happened.
  @Test
  void reachesTheTopWithinTwoSeconds() {
    Command raise = elevator.moveTo(kMaxHeightMeters);
    // A command does nothing until it is scheduled. A button's onTrue() does this for you on the
    // robot; a test has to do it itself.
    CommandScheduler.getInstance().schedule(raise);

    runFor(2.0);

    assertEquals(kMaxHeightMeters, elevator.getHeightMeters(), 0.02);
    // moveTo finishes when the elevator gets there, so it shouldn't still be running.
    assertFalse(raise.isScheduled(), "moveTo should have finished");
  }

  // Part 3: write a test that raises the elevator to the top, then checks that moveTo(0.0)
  // brings it back down within two seconds.

  // TRY IT: add a test that moveTo(5.0), higher than the elevator goes, stops at
  // kMaxHeightMeters instead.

  // TRY IT: write an ArmTest the same way (copy this file) that checks the arm reaches 60 deg
  // within two seconds. Arm angles are radians: use Units.degreesToRadians.
}
