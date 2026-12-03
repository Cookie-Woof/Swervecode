// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.Constants.ModuleConstants.kWheelRadiusMeters;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import frc.robot.Constants.ModuleConstants.ModuleConfig;

/**
 * One swerve module, independent of hardware. Wraps a ModuleIO (real or sim) and converts between
 * wheel radians (what the IO speaks) and meters (what kinematics speaks). Not a subsystem: Drive
 * calls periodic() on all four modules, inside its odometry lock.
 */
public class Module {
  private final ModuleIO io;
  private final ModuleIO.ModuleIOInputs inputs = new ModuleIO.ModuleIOInputs();
  private final String name;

  private final Alert driveDisconnectedAlert;
  private final Alert steerDisconnectedAlert;
  private final Alert steerEncoderDisconnectedAlert;

  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(ModuleIO io, ModuleConfig config) {
    this.io = io;
    this.name = config.name();
    driveDisconnectedAlert =
        new Alert("Disconnected drive motor on module " + name + ".", AlertType.kError);
    steerDisconnectedAlert =
        new Alert("Disconnected steer motor on module " + name + ".", AlertType.kError);
    steerEncoderDisconnectedAlert =
        new Alert("Disconnected CANcoder on module " + name + ".", AlertType.kError);
  }

  /** Reads the IO and builds this loop's odometry samples. Drive calls this every loop. */
  public void periodic() {
    io.updateInputs(inputs);

    // Turn each raw sample (wheel radians + angle) into a SwerveModulePosition (meters + angle).
    int sampleCount = inputs.odometryTimestamps.length;
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = inputs.odometryDrivePositionsRad[i] * kWheelRadiusMeters;
      odometryPositions[i] =
          new SwerveModulePosition(positionMeters, inputs.odometrySteerPositions[i]);
    }

    driveDisconnectedAlert.set(!inputs.driveConnected);
    steerDisconnectedAlert.set(!inputs.steerConnected);
    steerEncoderDisconnectedAlert.set(!inputs.steerEncoderConnected);
  }

  /**
   * Drives the module toward a target state. Modifies {@code state} in place, so after this call it
   * holds the optimized setpoint (useful for logging).
   */
  public void runSetpoint(SwerveModuleState state) {
    // Never turn more than 90°: flip the angle by 180° and reverse the wheel instead.
    state.optimize(getAngle());
    // Slow the wheel while it is still pointing the wrong way (cos of the angle error).
    state.cosineScale(inputs.steerPosition);

    io.setDriveVelocity(state.speedMetersPerSecond / kWheelRadiusMeters);
    io.setSteerPosition(state.angle);
  }

  /** Points the module straight ahead and drives at a fixed voltage (for characterization). */
  public void runCharacterization(double volts) {
    io.setDriveOpenLoop(volts);
    io.setSteerPosition(Rotation2d.kZero);
  }

  /** Cuts output to both motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setSteerOpenLoop(0.0);
  }

  /** Current module angle. */
  public Rotation2d getAngle() {
    return inputs.steerPosition;
  }

  /** Total distance the wheel has rolled, in meters. */
  public double getPositionMeters() {
    return inputs.drivePositionRad * kWheelRadiusMeters;
  }

  /** Wheel surface speed, in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * kWheelRadiusMeters;
  }

  /** Distance + angle, for odometry. */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Speed + angle, for kinematics and logging. */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  /** Odometry samples from this loop (one in sim, several on the real robot). */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Timestamps (FPGA seconds) matching getOdometryPositions(). */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Raw wheel position in radians, for wheel-radius characterization. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad;
  }

  /** Raw wheel speed in rad/s, for feedforward characterization. */
  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocityRadPerSec;
  }

  /** Short label ("FL", "FR", "BL", "BR"). */
  public String getName() {
    return name;
  }

  /** The raw inputs from this loop, for logging volts/amps. */
  public ModuleIO.ModuleIOInputs getInputs() {
    return inputs;
  }
}
