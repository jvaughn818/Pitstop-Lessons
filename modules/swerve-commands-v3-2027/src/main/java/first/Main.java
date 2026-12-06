// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
//
// Pitstop training lesson: Swerve Drive with Commands v3 (2027 / SystemCore)
// Owner: Pitstop | Author: jvaughn818

// Changed in 2027: robot code lives under the `first` package (Main here, the rest in
// first.robot) instead of 2026's `frc.robot`. Main now imports Robot, because they are in
// different packages.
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
 * variables to this class, or any initialization at all.
 */
public final class Main {
  private Main() {}

  public static void main(String... args) {
    // Robot::new is a method reference: "a way to make a new Robot". WPILib calls it once,
    // after it has set up the hardware and the connection to the Driver Station.
    RobotBase.startRobot(Robot::new);
  }
}
