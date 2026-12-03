// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * Every physical and tuning number used by the robot code lives here. Units are part of every
 * name. Module order is always FL, FR, BL, BR. Coordinates: +X forward, +Y left, CCW positive.
 */
public final class Constants {
  private Constants() {}

  /** Values for one swerve module (gearing, wheel, motors, gains, CAN IDs). */
  public static final class ModuleConstants {
    private ModuleConstants() {}

    // ---------------- Gearing and wheel ----------------
    /** SDS MK4n L3+ drive reduction (motor rotations per wheel rotation). TODO verify on SDS. */
    public static final double kDriveGearRatio = 5.36;
    /** SDS MK4n steer reduction (motor rotations per module rotation). */
    public static final double kSteerGearRatio = 18.75;
    /** Nominal 4 in wheel. TODO replace with wheel-radius characterization result. */
    public static final double kWheelRadiusMeters = Units.inchesToMeters(2.0);

    // ---------------- Motor models (used by simulation and max-speed math) ----------------
    /** Kraken X60 drive motor, FOC commutation. */
    public static final DCMotor kDriveMotor = DCMotor.getKrakenX60Foc(1);
    /** Kraken X44 steer motor. */
    public static final DCMotor kSteerMotor = DCMotor.getKrakenX44(1);

    // ---------------- Current limits ----------------
    /** Drive stator limit. TODO replace with measured slip current. */
    public static final double kDriveStatorCurrentLimitAmps = 80.0;
    /** Steer stator limit. */
    public static final double kSteerStatorCurrentLimitAmps = 40.0;

    // ---------------- Simulation ----------------
    /** Moment of inertia of the simulated drive mechanism. */
    public static final double kSimDriveInertiaKgMetersSq = 0.025;
    /** Moment of inertia of the simulated steer mechanism. */
    public static final double kSimSteerInertiaKgMetersSq = 0.004;
    public static final double kSimDriveKp = 0.05; // volts per (rad/s of wheel error)
    public static final double kSimDriveKs = 0.0; // volts
    public static final double kSimDriveKvVoltSecPerRad = kDriveGearRatio / kDriveMotor.KvRadPerSecPerVolt; // V/(wheel rad/s)
    public static final double kSimSteerKp = 8.0; // volts per radian of error
    public static final double kSimSteerKd = 0.0; // volts per (rad/s)

    // ---------------- Real robot Slot0 gains (Phoenix 6 units) ----------------
    public static final double kDriveKp = 0.1; // volts per (rot/s of wheel error)
    public static final double kDriveKs = 0.0; // volts
    public static final double kDriveKv = 0.124; // volts per (rot/s). TODO characterize
    public static final double kSteerKp = 100.0; // volts per rotation of error
    public static final double kSteerKd = 0.5; // volts per (rot/s)

    // ---------------- Per-module hardware config ----------------
    /**
     * CAN IDs and calibration for one module.
     *
     * @param name short label used in logs ("FL", "FR", "BL", "BR")
     * @param driveId CAN ID of the drive TalonFX (Kraken X60)
     * @param steerId CAN ID of the steer TalonFX (Kraken X44)
     * @param cancoderId CAN ID of the module's CANcoder
     * @param encoderOffsetRot CANcoder magnet offset in rotations (set during bring-up)
     * @param driveInverted true if positive volts drive the wheel backwards
     * @param steerInverted true if positive volts turn the module clockwise
     */
    public record ModuleConfig(
        String name,
        int driveId,
        int steerId,
        int cancoderId,
        double encoderOffsetRot,
        boolean driveInverted,
        boolean steerInverted) {}

    // TODO all IDs / offsets / inversions are placeholders until the robot is wired.
    public static final ModuleConfig kFrontLeft = new ModuleConfig("FL", 1, 2, 3, 0.0, false, false);
    public static final ModuleConfig kFrontRight =
        new ModuleConfig("FR", 4, 5, 6, 0.0, false, false);
    public static final ModuleConfig kBackLeft = new ModuleConfig("BL", 7, 8, 9, 0.0, false, false);
    public static final ModuleConfig kBackRight =
        new ModuleConfig("BR", 10, 11, 12, 0.0, false, false);

    /** All modules, always in FL, FR, BL, BR order. */
    public static final ModuleConfig[] kAllModules = {
      kFrontLeft, kFrontRight, kBackLeft, kBackRight
    };
  }

  /** Values for the whole drivetrain (geometry, speeds, CAN bus, gyro). */
  public static final class DriveConstants {
    private DriveConstants() {}

    // ---------------- Geometry ----------------
    /** Left-right distance between wheel centers. TODO measure. */
    public static final double kTrackWidthMeters = 0.57;
    /** Front-back distance between wheel centers. TODO measure. */
    public static final double kWheelBaseMeters = 0.57;

    /** Module positions from robot center, FL, FR, BL, BR (+X forward, +Y left). */
    public static final Translation2d[] kModuleTranslations = {
      new Translation2d(kWheelBaseMeters / 2.0, kTrackWidthMeters / 2.0), // FL
      new Translation2d(kWheelBaseMeters / 2.0, -kTrackWidthMeters / 2.0), // FR
      new Translation2d(-kWheelBaseMeters / 2.0, kTrackWidthMeters / 2.0), // BL
      new Translation2d(-kWheelBaseMeters / 2.0, -kTrackWidthMeters / 2.0) // BR
    };

    /** Distance from robot center to a wheel (used for rotation speed). */
    public static final double kDriveBaseRadiusMeters =
        Math.hypot(kWheelBaseMeters / 2.0, kTrackWidthMeters / 2.0);

    // ---------------- Speed limits (derived, never hard-coded) ----------------
    /** Motor free speed / gear ratio * wheel radius = top wheel surface speed. */
    public static final double kMaxLinearSpeedMetersPerSec =
        ModuleConstants.kDriveMotor.freeSpeedRadPerSec
            / ModuleConstants.kDriveGearRatio
            * ModuleConstants.kWheelRadiusMeters;
    /** Spinning in place at top wheel speed. */
    public static final double kMaxAngularSpeedRadPerSec =
        kMaxLinearSpeedMetersPerSec / kDriveBaseRadiusMeters;

    // ---------------- CAN bus, gyro, odometry ----------------
    /** Must match the CANivore name set in Phoenix Tuner X. TODO confirm. */
    public static final String kCanivoreName = "canivore";
    /** Pigeon 2.0 CAN ID. TODO confirm. */
    public static final int kPigeonId = 13;
    /** High-frequency odometry rate (CAN FD on CANivore). */
    public static final double kOdometryFrequencyHz = 250.0;

    // ---------------- Heading lock (DriveCommands.joystickDriveAtAngle) ----------------
    public static final double kAngleKp = 5.0; // (rad/s) per rad of heading error
    public static final double kAngleKd = 0.4; // (rad/s) per (rad/s) of error change
    public static final double kAngleMaxVelocityRadPerSec = 8.0;
    public static final double kAngleMaxAccelRadPerSecSq = 20.0;
  }

  /** Driver controller settings. */
  public static final class OIConstants {
    private OIConstants() {}

    public static final int kDriverControllerPort = 0;
    /** Stick inputs smaller than this are treated as zero. */
    public static final double kDeadband = 0.1;
  }

  /** Autonomous / PathPlanner settings. Filled in during Phase 7 (mass, MOI, COF 1.2, PID 5/0/0). */
  public static final class AutoConstants {
    private AutoConstants() {}
  }
}
