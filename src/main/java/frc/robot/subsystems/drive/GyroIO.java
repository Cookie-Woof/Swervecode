// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * The hardware layer of the gyro. GyroIOPigeon2 implements it on the real robot. In simulation we
 * use an empty implementation ({@code new GyroIO() {}}): connected stays false, so Drive works out
 * the heading from the wheel movements instead.
 *
 * <p>Units: yaw is a Rotation2d (CCW positive), yaw velocity is radians per second.
 */
public interface GyroIO {

  /** Everything we read from the gyro, filled once per loop by updateInputs(). */
  public static class GyroIOInputs {
    public boolean connected = false;
    public Rotation2d yawPosition = Rotation2d.kZero; // robot heading
    public double yawVelocityRadPerSec = 0.0; // how fast the robot is turning

    // ---------------- High-frequency odometry samples ----------------
    // Same idea as in ModuleIO: index i of both arrays is the same moment in time,
    // and lines up with sample i from the modules.
    public double[] odometryYawTimestamps = new double[] {}; // seconds (FPGA time)
    public Rotation2d[] odometryYawPositions = new Rotation2d[] {};
  }

  /** Reads the latest values from the gyro into {@code inputs}. */
  public default void updateInputs(GyroIOInputs inputs) {}
}
