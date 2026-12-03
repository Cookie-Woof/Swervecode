// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import static frc.robot.Constants.DriveConstants.*;
import static frc.robot.Constants.OIConstants.kDeadband;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.drive.Drive;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/** Commands for driving with a controller. All stick inputs are -1..1. */
public final class DriveCommands {
  private DriveCommands() {}

  /**
   * Field-relative drive. Left stick moves, right stick turns.
   *
   * @param xSupplier forward/back (+ = away from your driver station)
   * @param ySupplier left/right (+ = left)
   * @param omegaSupplier rotation (+ = counter-clockwise)
   */
  public static Command joystickDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier) {
    return Commands.run(
        () -> {
          Translation2d linear =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());

          // Rotation: deadband, then square (keeping the sign) for finer control at low speed.
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), kDeadband);
          omega = Math.copySign(omega * omega, omega);

          ChassisSpeeds fieldSpeeds =
              new ChassisSpeeds(
                  linear.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                  linear.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                  omega * drive.getMaxAngularSpeedRadPerSec());
          drive.runVelocity(
              ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, getDriverHeading(drive)));
        },
        drive);
  }

  /**
   * Field-relative drive with the robot's heading locked to an angle. Left stick moves, the robot
   * turns by itself to face {@code rotationSupplier}.
   */
  public static Command joystickDriveAtAngle(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      Supplier<Rotation2d> rotationSupplier) {
    ProfiledPIDController angleController =
        new ProfiledPIDController(
            kAngleKp,
            0.0,
            kAngleKd,
            new TrapezoidProfile.Constraints(
                kAngleMaxVelocityRadPerSec, kAngleMaxAccelRadPerSecSq));
    // -180° and +180° are the same heading, so turn the short way.
    angleController.enableContinuousInput(-Math.PI, Math.PI);

    return Commands.run(
            () -> {
              Translation2d linear =
                  getLinearVelocityFromJoysticks(
                      xSupplier.getAsDouble(), ySupplier.getAsDouble());

              double omega =
                  angleController.calculate(
                      drive.getRotation().getRadians(), rotationSupplier.get().getRadians());

              ChassisSpeeds fieldSpeeds =
                  new ChassisSpeeds(
                      linear.getX() * drive.getMaxLinearSpeedMetersPerSec(),
                      linear.getY() * drive.getMaxLinearSpeedMetersPerSec(),
                      omega);
              drive.runVelocity(
                  ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, getDriverHeading(drive)));
            },
            drive)
        // Start the profile from where the robot is facing now, not from an old value.
        .beforeStarting(() -> angleController.reset(drive.getRotation().getRadians()));
  }

  /**
   * Turns stick x/y into a direction + speed (each part -1..1). Deadband and squaring are applied to
   * the stick's distance from center, not to x and y separately, so diagonals stay diagonal.
   */
  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    double magnitude = MathUtil.applyDeadband(Math.hypot(x, y), kDeadband);
    magnitude = Math.min(magnitude, 1.0); // a stick pushed into a corner can read more than 1
    magnitude = magnitude * magnitude;
    Rotation2d direction = new Rotation2d(Math.atan2(y, x));
    return new Translation2d(magnitude, direction);
  }

  /**
   * The robot heading as seen from the driver's side of the field. Field coordinates always start
   * at the blue wall, so on the red alliance "forward" for the driver is the opposite way: add 180°.
   * If the alliance isn't known yet (no Driver Station / FMS), assume blue instead of crashing.
   */
  private static Rotation2d getDriverHeading(Drive drive) {
    boolean isRed = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red;
    return isRed ? drive.getRotation().plus(Rotation2d.kPi) : drive.getRotation();
  }
}
