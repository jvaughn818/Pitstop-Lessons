// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
//
// Pitstop training lesson: Robot Starter (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: robot code lives under the `first` package (Main here, the rest in
// first.robot) instead of 2026's `frc.robot`.
package first;

import first.robot.Robot;
// Changed in 2027: WPILib's classes moved from edu.wpi.first.wpilibj to org.wpilib.* packages.
// RobotBase is now in org.wpilib.framework.
import org.wpilib.framework.RobotBase;

/**
 * Where the program starts. Java runs {@code main()}, which hands control to WPILib; WPILib then
 * creates your {@link Robot} and calls its methods for the rest of the match.
 *
 * <p>Every WPILib project has this file, and you almost never change it. Do NOT add any static
 * variables to this class, or any initialization at all. Unless you know what you are doing, do
 * not modify this file except to change the parameter class to the startRobot call.
 */
public final class Main {
  // A private constructor: nobody should ever make a Main object, only run main().
  private Main() {}

  public static void main(String... args) {
    // Robot::new is a method reference: "a way to make a new Robot". WPILib calls it once,
    // after it has set up the hardware (or the simulator) and the connection to the Driver
    // Station.
    RobotBase.startRobot(Robot::new);
  }
}
