// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
//
// Pitstop training lesson: Full Robot (2026)
// Owner: Pitstop | Author: jvaughn818

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * Where the program starts. Java runs {@code main()}, which hands control to WPILib; WPILib then
 * creates your {@link Robot} and calls its methods for the rest of the match.
 *
 * <p>Every WPILib project has this file, and you almost never change it. Do NOT add any static
 * variables to this class, or any initialization at all. Unless you know what you are doing, do not
 * modify this file except to change the parameter class to the startRobot call.
 */
public final class Main {
  private Main() {}

  public static void main(String... args) {
    // Robot::new is a method reference: "a way to make a new Robot". WPILib calls it once,
    // after it has set up the hardware and the connection to the Driver Station.
    RobotBase.startRobot(Robot::new);
  }
}
