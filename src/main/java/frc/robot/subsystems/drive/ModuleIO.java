// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * The hardware layer of one swerve module. Two classes implement it: ModuleIOTalonFX (real robot)
 * and ModuleIOSim (simulator). Module.java only talks to this interface, so the same code runs in
 * both places.
 *
 * <p>Units: drive is in radians of the WHEEL (not the motor), steer angle is the angle of the
 * MODULE. Converting from motor rotations happens inside the implementing classes.
 */
public interface ModuleIO {

  /** Everything we read from one module, filled once per loop by updateInputs(). */
  public static class ModuleIOInputs {
    // ---------------- Drive motor (Kraken X60) ----------------
    public boolean driveConnected = false;
    public double drivePositionRad = 0.0; // total wheel rotation
    public double driveVelocityRadPerSec = 0.0; // wheel speed
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    // ---------------- Steer motor (Kraken X44) + CANcoder ----------------
    public boolean steerConnected = false;
    public boolean steerEncoderConnected = false;
    public Rotation2d steerAbsolutePosition = Rotation2d.kZero; // straight from the CANcoder
    public Rotation2d steerPosition = Rotation2d.kZero; // the angle the motor controller uses
    public double steerVelocityRadPerSec = 0.0;
    public double steerAppliedVolts = 0.0;
    public double steerCurrentAmps = 0.0;

    // ---------------- High-frequency odometry samples ----------------
    // On the real robot several samples arrive between loops (250 Hz vs 50 Hz).
    // Index i of each array belongs to the same moment in time.
    public double[] odometryTimestamps = new double[] {}; // seconds (FPGA time)
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometrySteerPositions = new Rotation2d[] {};
  }

  /** Reads the latest values from the hardware (or simulator) into {@code inputs}. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** Runs the drive motor at a fixed voltage (used for characterization). */
  public default void setDriveOpenLoop(double volts) {}

  /** Runs the steer motor at a fixed voltage. */
  public default void setSteerOpenLoop(double volts) {}

  /** Closed-loop wheel speed. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** Closed-loop module angle. */
  public default void setSteerPosition(Rotation2d rotation) {}
}
